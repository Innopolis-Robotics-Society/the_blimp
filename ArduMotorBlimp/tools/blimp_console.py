#!/usr/bin/env python3
"""MotorBlimp console: one browser window instead of MAVProxy plus scripts.

The console is the only program that holds the flight-controller link.  It
shows live state, edits parameters, runs the calibrations, arms and drives
the motors from on-screen sticks.  "Free the port" closes the link so that
esc-configurator can use the USB port, and "Connect" takes it back.

Everything the vehicle reports is also recorded, ten times a second, to
~/blimp_console_<time>.csv (sticks as the vehicle sees them, motor outputs,
attitude, messages), so a problem can be looked at afterwards.

    blimp_console.py                              # first /dev/cu.usbmodem*
    blimp_console.py --master /dev/cu.usbmodem101
    blimp_console.py --master udpout:172.20.10.5:14550    # ESP32 bridge
    blimp_console.py --master udpin:127.0.0.1:14551       # next to MAVProxy
                                                          # (--out=udp:127.0.0.1:14551)

The page is served on http://127.0.0.1:8765 for this computer only.
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import queue
import re
import subprocess
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

mavlink = mavutil.mavlink

GCS_SYSID = 255  # must match MAV_GCS_SYSID on the vehicle (default 255)
NEUTRAL = 1500
PWM_IGNORE = 65535  # leave the channel to the real receiver
PWM_RELEASE = 0  # hand an overridden channel back to the receiver
OVERRIDE_PERIOD = 0.05
STICK_TIMEOUT = 1.0  # page silent this long: centre the on-screen sticks
VTX_TIMEOUT = 5.0  # page silent this long: stop acting as a transmitter
FORCE_MAGIC = 21196  # MAV_CMD_COMPONENT_ARM_DISARM param2: bypass checks
MODES = {0: "MANUAL", 4: "HOLD", 10: "AUTO", 15: "GUIDED"}
SERIAL_GLOBS = ("/dev/cu.usbmodem*", "/dev/cu.usbserial*", "/dev/cu.SLAB*",
                "/dev/ttyACM*", "/dev/ttyUSB*")

# (parameter, expected value, what goes wrong otherwise)
CHECKS = (
    ("SERVO1_TRIM", 1500, "motor neutral must be 1500"),
    ("SERVO2_TRIM", 1500, "motor neutral must be 1500"),
    ("SERVO3_TRIM", 1500, "motor neutral must be 1500"),
    ("SERVO4_TRIM", 1500, "motor neutral must be 1500"),
)
# The horizontal motors are found through SERVOn_FUNCTION: they live on
# outputs 5/6 by default and on 7/8 after a move to the spare pads.
MOTOR_FUNCTIONS = {1: 33, 2: 34, 3: 35, 4: 36, 5: 37, 6: 38}
HORIZONTAL_MOTORS = (5, 6)
HORIZONTAL_RANGE = (
    ("TRIM", 1500, "neutral must be 1500 (a DShot output outside the 3D mask gets 1000)"),
    ("MIN", 1000, "the external ESC range is 1000..2000"),
    ("MAX", 2000, "the external ESC range is 1000..2000"),
)
STABILISATION = ("ATC_ANG_RLL_P", "ATC_ANG_PIT_P", "ATC_RAT_RLL_P",
                 "ATC_RAT_PIT_P", "ATC_RAT_YAW_P")
# Parameters the page shows outside the full table.
WATCH = ("SERVO_BLH_RVMASK", "SERVO_BLH_MASK",
         *(f"SERVO{output}_REVERSED" for output in range(1, 9)),
         "MAN_FWD_MAX", "MAN_UP_MAX", "MIX_OUT_MAX", "MIX_DEADBAND",
         "MAV_SYSID", "SERIAL4_BAUD")

ACCEL_HINTS = (
    ("level", "Level, as in flight"),
    ("left", "On its LEFT side"),
    ("right", "On its RIGHT side"),
    ("nose down", "Nose DOWN"),
    ("nose up", "Nose UP"),
    ("back", "On its BACK (upside down)"),
)


def same_value(a: float, b: float) -> bool:
    """Parameters travel as float32, so 0.02 comes back as 0.0199999996."""
    return abs(a - b) <= max(1e-6, 1e-5 * max(abs(a), abs(b)))


def parse_parm(text: str):
    """Yield (name, value) from MAVProxy/Mission Planner parameter text."""
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        parts = [p for p in re.split(r"[,\s]+", line) if p]
        if len(parts) < 2:
            continue
        try:
            yield parts[0], float(parts[1])
        except ValueError:
            continue


def normalise_endpoint(text: str) -> str:
    """Accept a bare address the way people type it.

    "192.168.2.1" or "192.168.2.1:14550" means "send to that UDP address"
    (the ESP32 bridge).  Without a prefix pymavlink would instead try to
    listen on that address and fail with "can't assign requested address".
    """
    text = text.strip()
    if not text or text.startswith("/") or re.match(r"^[a-z]+:", text):
        return text
    if re.match(r"^[\w.\-]+(:\d+)?$", text):
        return "udpout:" + (text if ":" in text else text + ":14550")
    return text


def serial_ports() -> list:
    found = []
    for pattern in SERIAL_GLOBS:
        found.extend(sorted(glob.glob(pattern)))
    return found


def port_holders(path: str) -> list:
    """Other programs that have the serial port open.

    macOS lets two programs open one port; each then steals bytes from the
    other and both see garbage, so the console refuses to join in.
    """
    try:
        listing = subprocess.run(["lsof", "-Fpc", path], capture_output=True,
                                 text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    holders, pid = [], None
    for line in listing.splitlines():
        if line.startswith("p"):
            pid = int(line[1:])
        elif line.startswith("c") and pid not in (None, os.getpid()):
            holders.append(f"{line[1:]} (pid {pid})")
    return holders


class Link:
    """Owns the MAVLink connection.  Only its own thread touches the port."""

    def __init__(self, endpoint: str, baud: int, wanted_system: int) -> None:
        self._lock = threading.RLock()
        self._param_cond = threading.Condition(self._lock)
        self._tasks: "queue.Queue" = queue.Queue()
        self._stop = threading.Event()
        self.endpoint = endpoint
        self.baud = baud
        self.wanted_system = wanted_system
        self.want = bool(endpoint)
        self._reopen = False
        self.conn = None
        self.status = "port released"
        self.texts: deque = deque(maxlen=400)
        self._recorder = None
        self._record_file = None
        self._record_flushed = 0.0
        self.ekf_flags = None
        self._text_n = 0
        self._text_chunks = {}
        self.params = {}
        self.params_rev = 0
        self.param_count = 0
        self.params_loading = False
        self._param_indices = set()
        self._param_last_rx = 0.0
        self._param_retries = 0
        self._param_progress = 0
        self._param_retry_at = 0.0
        # "owner" is the browser tab that switched the sticks on: a second
        # tab left open must not fight it with its own centred sliders.
        self.vtx = {"enabled": False, "ch": [NEUTRAL] * 4, "estop": False,
                    "seen": 0.0, "stale": False, "owner": ""}
        self._estop_clear_until = 0.0
        self._release_count = 0
        self._next_override = 0.0
        self._next_heartbeat = 0.0
        self._reset_vehicle()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    # ------------------------------------------------------------ lifecycle

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        # Hand the sticks back before leaving; never disarm behind the
        # pilot's back, a real transmitter may be flying the vehicle.
        if self.conn is not None and self.tsys and \
                (self.vtx["enabled"] or self.vtx["estop"]):
            self.set_vtx(False)
            time.sleep(0.4)
        self._stop.set()
        self._thread.join(timeout=2)

    def _reset_vehicle(self) -> None:
        self.tsys = 0
        self.tcomp = 0
        self.last_hb = 0.0
        self.armed = False
        self.mode = None
        self.battery = {"voltage": None, "current": None, "remaining": None}
        self.attitude = {"roll": None, "pitch": None, "yaw": None}
        self.rc = {"count": None, "ch": [None] * 8, "rssi": None}
        self.servo = [None] * 8
        self._streams_requested = False
        self._params_requested = False
        self.accel = {"active": False, "step": 0, "waiting": False,
                      "prompt": "", "hint": "", "result": ""}
        self.mag = {}

    def connect(self, endpoint: str) -> None:
        endpoint = normalise_endpoint(endpoint)
        with self._lock:
            if endpoint and endpoint != self.endpoint:
                self.endpoint = endpoint
                self._reopen = True  # the link thread closes the old port
            self.want = bool(self.endpoint)

    def disconnect(self) -> None:
        with self._lock:
            self.want = False

    def say(self, text: str, severity: int = 6, source: str = "GUI") -> None:
        with self._lock:
            self._text_n += 1
            self.texts.append({"n": self._text_n, "t": time.time(),
                               "sev": severity, "src": source, "text": text})
            self._record(text=f"{source}: {text}")

    def _record(self, text: str = "") -> None:
        """Append one row to the recording: a snapshot, or a message."""
        if self._recorder is None:
            name = Path.home() / time.strftime("blimp_console_%Y%m%d_%H%M%S.csv")
            self._record_file = open(name, "w", newline="")
            self._recorder = csv.writer(self._record_file)
            # out1..out8 are the output pads, not the motors: with the
            # horizontal motors moved to M7/M8 their commands are in out7/out8.
            self._recorder.writerow(
                ["time", "armed", "mode"] + [f"rc{i}" for i in range(1, 7)]
                + [f"out{i}" for i in range(1, 9)]
                + ["roll", "pitch", "yaw", "volts", "virtual_tx", "ekf_flags",
                   "text"])
        now = time.time()
        stamp = time.strftime("%H:%M:%S", time.localtime(now)) + \
            f".{int(now * 10) % 10}"
        if text:
            row = [stamp] + [""] * 22 + [text]
        else:
            row = [stamp, int(self.armed), self.mode] + self.rc["ch"][:6] \
                + self.servo[:8] + [self.attitude["roll"], self.attitude["pitch"],
                                    self.attitude["yaw"], self.battery["voltage"],
                                    int(self.vtx["enabled"]), self.ekf_flags, ""]
        self._recorder.writerow(row)
        if now - self._record_flushed > 1.0:
            self._record_file.flush()
            self._record_flushed = now

    def run(self, task) -> bool:
        """Queue task(conn) for the link thread; False when not connected."""
        if self.conn is None or not self.tsys:
            return False
        self._tasks.put(task)
        return True

    # ---------------------------------------------------------- link thread

    def _open(self) -> bool:
        if self.endpoint.startswith("/dev/"):
            if not os.path.exists(self.endpoint):
                # The port name changes with the USB socket and after a flash.
                ports = serial_ports()
                if len(ports) != 1:
                    self.status = f"port {self.endpoint} not found"
                    return False
                self.endpoint = ports[0]
            holders = port_holders(self.endpoint)
            if holders:
                self.status = "port in use by: " + ", ".join(holders)
                return False
        try:
            self.conn = mavutil.mavlink_connection(
                self.endpoint, baud=self.baud, source_system=GCS_SYSID,
                source_component=mavlink.MAV_COMP_ID_MISSIONPLANNER,
                robust_parsing=True, autoreconnect=False)
        except Exception as error:  # serial, socket and OS errors alike
            self.conn = None
            self.status = f"cannot open: {error}"
            return False
        with self._lock:
            self._reset_vehicle()
        self.status = "port open, waiting for the flight controller"
        return True

    def _close(self, why: str) -> None:
        if self.conn is not None:
            try:
                self.conn.close()
            except Exception:
                pass
            self.conn = None
            self.say(f"Link closed: {why}")
        with self._lock:
            self._reset_vehicle()
            self.vtx.update(enabled=False, estop=False, stale=False,
                            ch=[NEUTRAL] * 4, owner="")
            self.params_loading = False
            self._param_cond.notify_all()
        self.status = why
        while not self._tasks.empty():
            self._tasks.get_nowait()

    def _loop(self) -> None:
        while not self._stop.is_set():
            if self._reopen:
                self._reopen = False
                if self.conn is not None:
                    self._close("reconnecting")
            if not self.want:
                if self.conn is not None:
                    self._close("port released")
                self.status = "port released"
                time.sleep(0.1)
                continue
            if self.conn is None and not self._open():
                time.sleep(1.0)
                continue
            try:
                while not self._tasks.empty():
                    self._tasks.get_nowait()(self.conn)
                self._periodic()
                message = self.conn.recv_match(blocking=True, timeout=0.02)
                if message is not None:
                    self._handle(message)
                if self.endpoint.startswith("/dev/") and \
                        not os.path.exists(self.endpoint):
                    raise OSError("port disappeared (board rebooting?)")
            except Exception as error:
                self._close(f"link lost: {error}")
                time.sleep(1.0)
        if self.conn is not None:
            self._close("console stopped")

    def _periodic(self) -> None:
        now = time.monotonic()
        mav = self.conn.mav
        if now >= self._next_heartbeat:
            # A UDP bridge only starts forwarding once we have sent to it.
            mav.heartbeat_send(mavlink.MAV_TYPE_GCS,
                               mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self._next_heartbeat = now + 1.0
        if not self.tsys:
            return

        if not self._streams_requested:
            mav.request_data_stream_send(self.tsys, self.tcomp,
                                         mavlink.MAV_DATA_STREAM_ALL, 4, 1)
            for message_id in (mavlink.MAVLINK_MSG_ID_RC_CHANNELS,
                               mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
                               mavlink.MAVLINK_MSG_ID_ATTITUDE,
                               mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT):
                mav.command_long_send(
                    self.tsys, self.tcomp,
                    mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    message_id, 100000, 0, 0, 0, 0, 0)
            self._streams_requested = True
        if not self._params_requested:
            self._request_params()

        if self.params_loading and now - self._param_last_rx > 1.5:
            # A lossy radio link drops part of the list.  Keep asking for the
            # missing ones for as long as they keep arriving; only eight
            # rounds in a row with nothing new count as a failure.
            if len(self._param_indices) > self._param_progress:
                self._param_retries = 0
            self._param_progress = len(self._param_indices)
            self._param_retries += 1
            self._param_last_rx = now
            missing = [i for i in range(self.param_count)
                       if i not in self._param_indices]
            if self._param_retries > 8:
                self.params_loading = False
                self._param_retry_at = now + 15.0
                self.say(f"Not all parameters were read: {len(self.params)} "
                         f"of {self.param_count}; will keep trying", 4)
            elif not self.param_count:
                mav.param_request_list_send(self.tsys, self.tcomp)
            else:
                for index in missing[:40]:
                    mav.param_request_read_send(self.tsys, self.tcomp,
                                                b"", index)
        elif not self.params_loading and self._params_requested and \
                len(self._param_indices) < self.param_count and \
                now >= self._param_retry_at:
            # Try again quietly: fields that depend on a missing parameter
            # stay disabled on the page until it arrives.
            self.params_loading = True
            self._param_retries = 0
            self._param_last_rx = now - 2.0

        with self._lock:
            vtx = self.vtx
            if vtx["enabled"]:
                silent = now - vtx["seen"]
                if silent > VTX_TIMEOUT:
                    vtx.update(enabled=False, stale=False, owner="")
                    self._release_count = 5
                    self.say("Virtual transmitter off: the page went silent", 4)
                elif silent > STICK_TIMEOUT and not vtx["stale"]:
                    vtx.update(stale=True, ch=[NEUTRAL] * 4)
            clearing = now < self._estop_clear_until
            if vtx["enabled"]:
                channels = list(vtx["ch"]) + [
                    PWM_IGNORE, 2000 if vtx["estop"] else 1000,
                    PWM_IGNORE, PWM_IGNORE]
            elif vtx["estop"] or clearing:
                channels = [PWM_IGNORE] * 5 + [
                    2000 if vtx["estop"] else 1000, PWM_IGNORE, PWM_IGNORE]
            else:
                channels = None
                if self._estop_clear_until:
                    self._estop_clear_until = 0.0
                    self._release_count = 5
        if now >= self._next_override:
            if channels is not None:
                mav.rc_channels_override_send(self.tsys, self.tcomp, *channels)
                self._next_override = now + OVERRIDE_PERIOD
            elif self._release_count > 0:
                mav.rc_channels_override_send(self.tsys, self.tcomp,
                                              *([PWM_RELEASE] * 8))
                self._release_count -= 1
                self._next_override = now + OVERRIDE_PERIOD

    def _request_params(self) -> None:
        with self._lock:
            self._param_indices = set()
            self.param_count = 0
            self.params_loading = True
            self._params_requested = True
            self._param_last_rx = time.monotonic()
            self._param_retries = 0
            self._param_progress = 0
        self.conn.mav.param_request_list_send(self.tsys, self.tcomp)

    def _handle(self, message) -> None:
        kind = message.get_type()
        if kind == "BAD_DATA":
            return
        source = message.get_srcSystem()
        now = time.monotonic()

        if kind == "HEARTBEAT":
            if message.type == mavlink.MAV_TYPE_GCS or \
                    message.get_srcComponent() != mavlink.MAV_COMP_ID_AUTOPILOT1:
                return
            if self.wanted_system and source != self.wanted_system:
                return
            with self._lock:
                if not self.tsys:
                    self.tsys = source
                    self.tcomp = message.get_srcComponent()
                    self.status = f"connected, system {source}"
                    self.say(f"Flight controller connected: system {source}")
                if source != self.tsys:
                    return
                if self.last_hb and now - self.last_hb > 3.0:
                    # It rebooted: streams are off again, and parameters
                    # may have changed or been cut off mid-list.
                    self._streams_requested = False
                    self._params_requested = False
                self.last_hb = now
                self.armed = bool(message.base_mode &
                                  mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode = message.custom_mode
            return

        if not self.tsys or source != self.tsys:
            return

        if kind == "STATUSTEXT":
            self._statustext(message)
        elif kind == "PARAM_VALUE":
            with self._param_cond:
                name = message.param_id
                previous = self.params.get(name)
                value = message.param_value
                self.params[name] = {
                    "value": None if value != value else value,
                    "type": message.param_type,
                    "seq": previous["seq"] + 1 if previous else 1,
                }
                if message.param_index != 65535:
                    self._param_indices.add(message.param_index)
                    self.param_count = message.param_count
                self.params_rev += 1
                self._param_last_rx = now
                if self.params_loading and self.param_count and \
                        len(self._param_indices) >= self.param_count:
                    self.params_loading = False
                    self.say(f"Parameters read: {len(self.params)}")
                self._param_cond.notify_all()
        elif kind == "SYS_STATUS":
            volts = message.voltage_battery
            amps = message.current_battery
            self.battery = {
                "voltage": None if volts == 65535 else volts / 1000.0,
                "current": None if amps < 0 else amps / 100.0,
                "remaining": None if message.battery_remaining < 0
                else message.battery_remaining,
            }
        elif kind == "ATTITUDE":
            self.attitude = {
                "roll": round(message.roll * 57.29578, 1),
                "pitch": round(message.pitch * 57.29578, 1),
                "yaw": round(message.yaw * 57.29578 % 360.0, 1),
            }
        elif kind == "RC_CHANNELS":
            self.rc = {
                "count": message.chancount,
                "ch": [getattr(message, f"chan{i}_raw") for i in range(1, 9)],
                "rssi": message.rssi,
            }
        elif kind == "SERVO_OUTPUT_RAW":
            self.servo = [getattr(message, f"servo{i}_raw")
                          for i in range(1, 9)]
            with self._lock:
                self._record()  # these arrive at 10 Hz: the recording's clock
        elif kind == "EKF_STATUS_REPORT":
            self.ekf_flags = message.flags
        elif kind == "COMMAND_ACK":
            self._command_ack(message)
        elif kind == "MAG_CAL_PROGRESS":
            self.mag[message.compass_id] = {
                "pct": message.completion_pct, "status": "running", "fitness": None}
        elif kind == "MAG_CAL_REPORT":
            good = message.cal_status == mavlink.MAG_CAL_SUCCESS
            self.mag[message.compass_id] = {
                "pct": 100 if good else 0,
                "status": "done" if good else "failed",
                "fitness": round(message.fitness, 1)}

    def _statustext(self, message) -> None:
        text = message.text
        chunk_id = getattr(message, "id", 0)
        if chunk_id:
            # Long texts arrive as 50-character chunks sharing one id.
            text = self._text_chunks.pop(chunk_id, "") + text
            if len(message.text) >= 50:
                self._text_chunks[chunk_id] = text
                return
        self.say(text, message.severity, "AP")

        accel = self.accel
        if not accel["active"]:
            return
        lowered = text.lower()
        if text.startswith("Place "):
            hint = next((ru for key, ru in ACCEL_HINTS if key in lowered), "")
            accel.update(waiting=True, prompt=text, hint=hint)
        elif "calibration successful" in lowered:
            accel.update(active=False, waiting=False,
                         result="Calibration successful")
        elif "calibration failed" in lowered or "calibration cancelled" in lowered:
            accel.update(active=False, waiting=False,
                         result="Calibration failed: run it again")

    def _command_ack(self, message) -> None:
        commands = mavlink.enums["MAV_CMD"]
        results = mavlink.enums["MAV_RESULT"]
        name = commands[message.command].name.replace("MAV_CMD_", "") \
            if message.command in commands else str(message.command)
        result = results[message.result].name.replace("MAV_RESULT_", "") \
            if message.result in results else str(message.result)
        accepted = message.result == mavlink.MAV_RESULT_ACCEPTED
        self.say(f"{name}: {'accepted' if accepted else 'REJECTED (' + result + ')'}",
                 6 if accepted else 3)

    # ------------------------------------------------------------- commands

    def _command_long(self, command: int, *params: float) -> bool:
        padded = list(params) + [0.0] * (7 - len(params))

        def task(conn):
            conn.mav.command_long_send(self.tsys, self.tcomp, command, 0,
                                       *padded)
        return self.run(task)

    def command(self, body: dict) -> dict:
        name = body.get("cmd")
        force = FORCE_MAGIC if body.get("force") else 0
        calibration = mavlink.MAV_CMD_PREFLIGHT_CALIBRATION
        sent = True
        if name == "arm":
            sent = self._command_long(
                mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1, force)
        elif name == "disarm":
            sent = self._command_long(
                mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, force)
        elif name == "mode":
            sent = self._command_long(
                mavlink.MAV_CMD_DO_SET_MODE,
                mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, int(body["mode"]))
        elif name == "reboot":
            sent = self._command_long(
                mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1)
        elif name == "gyrocal":
            sent = self._command_long(calibration, 1)
        elif name == "barocal":
            sent = self._command_long(calibration, 0, 0, 1)
        elif name == "level":
            sent = self._command_long(calibration, 0, 0, 0, 0, 2)
        elif name == "accelcal_simple":
            sent = self._command_long(calibration, 0, 0, 0, 0, 4)
        elif name == "accelcal":
            sent = self._command_long(calibration, 0, 0, 0, 0, 1)
            if sent:
                self.accel.update(active=True, step=0, waiting=False,
                                  prompt="", hint="", result="")
        elif name == "accel_next":
            # Same reply MAVProxy gives when Enter is pressed.
            accel = self.accel
            if not (accel["active"] and accel["waiting"]):
                return {"ok": False, "error": "the flight controller is not waiting for a position"}
            accel["step"] += 1
            accel["waiting"] = False
            step = accel["step"]
            sent = self.run(lambda conn: conn.mav.command_ack_send(step, 1))
        elif name == "magcal_start":
            self.mag = {}
            sent = self._command_long(
                mavlink.MAV_CMD_DO_START_MAG_CAL, 0, 1, 1, 0, 0)
        elif name == "magcal_accept":
            sent = self._command_long(mavlink.MAV_CMD_DO_ACCEPT_MAG_CAL, 0)
        elif name == "magcal_cancel":
            sent = self._command_long(mavlink.MAV_CMD_DO_CANCEL_MAG_CAL, 0)
        elif name == "params_refresh":
            sent = self.run(lambda conn: self._request_params())
        elif name == "vtx":
            return self.set_vtx(bool(body.get("enabled")),
                                str(body.get("owner", "")))
        elif name == "estop":
            return self.set_estop(bool(body.get("on")))
        else:
            return {"ok": False, "error": f"unknown command {name}"}
        return {"ok": True} if sent else {"ok": False, "error": "not connected"}

    def set_vtx(self, enabled: bool, owner: str = "") -> dict:
        if enabled and not self.tsys:
            return {"ok": False, "error": "not connected"}
        with self._lock:
            was = self.vtx["enabled"]
            self.vtx.update(enabled=enabled, ch=[NEUTRAL] * 4, stale=False,
                            seen=time.monotonic(),
                            owner=owner if enabled else "")
            if was and not enabled:
                self._release_count = 5
        if was != enabled:
            self.say("Virtual transmitter on: the console has the sticks" if enabled
                     else "Virtual transmitter off: the receiver has the sticks")
        return {"ok": True}

    def set_estop(self, on: bool) -> dict:
        if not self.tsys:
            return {"ok": False, "error": "not connected"}
        with self._lock:
            self.vtx["estop"] = on
            if not on:
                # Without a transmitter nothing else would clear the latch.
                self._estop_clear_until = time.monotonic() + 0.6
        return {"ok": True}

    def set_sticks(self, channels, owner: str = "") -> dict:
        with self._lock:
            if not self.vtx["enabled"]:
                return {"ok": False, "error": "the virtual transmitter is off"}
            if owner != self.vtx["owner"]:
                return {"ok": False, "error": "another tab controls the sticks"}
            self.vtx.update(
                ch=[int(min(2000, max(1000, value))) for value in channels[:4]],
                seen=time.monotonic(), stale=False)
        return {"ok": True}

    # ----------------------------------------------------------- parameters

    def set_param(self, name: str, value: float) -> dict:
        with self._lock:
            entry = self.params.get(name)
            if entry is None:
                return {"ok": False, "name": name,
                        "error": "no such parameter in this firmware"}
            kind, seq = entry["type"], entry["seq"]
        encoded = name.encode()
        for _ in range(3):
            if not self.run(lambda conn: conn.mav.param_set_send(
                    self.tsys, self.tcomp, encoded, float(value), kind)):
                return {"ok": False, "name": name, "error": "not connected"}
            deadline = time.monotonic() + 0.8
            with self._param_cond:
                while time.monotonic() < deadline and \
                        name in self.params and self.params[name]["seq"] == seq:
                    self._param_cond.wait(0.1)
                current = self.params.get(name)
                if current is not None and current["seq"] != seq:
                    stored = current["value"]
                    if stored is not None and same_value(stored, float(value)):
                        return {"ok": True, "name": name, "value": stored}
                    return {"ok": False, "name": name, "value": stored,
                            "error": f"the flight controller kept {stored:g}"}
        return {"ok": False, "name": name,
                "error": "the flight controller did not confirm the write"}

    def diff(self, text: str) -> list:
        items = []
        with self._lock:
            for name, value in parse_parm(text):
                entry = self.params.get(name)
                current = entry["value"] if entry else None
                items.append({
                    "name": name, "new": value, "current": current,
                    "known": entry is not None,
                    "changed": current is None or not same_value(current, value),
                })
        return items

    def export(self) -> str:
        with self._lock:
            return "".join(f"{name:<16s} {entry['value']:.7g}\n"
                           for name, entry in sorted(self.params.items())
                           if entry["value"] is not None)

    def motor_outputs(self) -> dict:
        """Output number (1-based) carrying each motor, from SERVOn_FUNCTION."""
        outputs = {}
        for output in range(1, 17):
            entry = self.params.get(f"SERVO{output}_FUNCTION")
            if entry is None or entry["value"] is None:
                continue
            for motor, function in MOTOR_FUNCTIONS.items():
                if same_value(entry["value"], function) and motor not in outputs:
                    outputs[motor] = output
        return outputs

    def _checks(self) -> list:
        if not self.params or self.params_loading:
            return []
        rows = []
        for name, expected, why in CHECKS:
            entry = self.params.get(name)
            if entry is None or entry["value"] is None:
                continue  # the simulator has no DShot parameters
            good = same_value(entry["value"], expected)
            rows.append({"name": name, "value": entry["value"], "ok": good,
                         "note": "" if good else f"should be {expected}: {why}"})
        outputs = self.motor_outputs()
        for motor in HORIZONTAL_MOTORS:
            output = outputs.get(motor)
            if output is None:
                rows.append({"name": f"Motor{motor}", "value": None, "ok": False,
                             "note": f"no SERVOn_FUNCTION is {MOTOR_FUNCTIONS[motor]}: "
                                     "the motor has no output"})
                continue
            for suffix, expected, why in HORIZONTAL_RANGE:
                name = f"SERVO{output}_{suffix}"
                entry = self.params.get(name)
                if entry is None or entry["value"] is None:
                    continue
                good = same_value(entry["value"], expected)
                rows.append({"name": name, "value": entry["value"], "ok": good,
                             "note": "" if good else
                             f"should be {expected}: {why}; output {output} "
                             f"carries Motor{motor}"})
        # DShot on M1-M4 only (15, external ESCs on PWM) or on M1-M4 plus the
        # outputs carrying the horizontal motors (63 on pads 5/6, 207 on 7/8).
        # Either way every DShot output must also be reversible: a DShot
        # output outside the 3D mask gets its neutral moved to 1000.
        mask = self.params.get("SERVO_BLH_MASK")
        mask_3d = self.params.get("SERVO_BLH_3DMASK")
        if mask is not None and mask_3d is not None:
            value, value_3d = int(mask["value"] or 0), int(mask_3d["value"] or 0)
            horizontal_bits = sum(1 << (outputs[motor] - 1)
                                  for motor in HORIZONTAL_MOTORS if motor in outputs)
            good = (value_3d == value and value & 15 == 15 and
                    value & ~(15 | horizontal_bits) == 0)
            rows.append({"name": "SERVO_BLH_MASK", "value": value, "ok": good,
                         "note": "" if good else
                         f"3D mask is {value_3d}: both must be 15 (horizontals "
                         f"on PWM) or {15 | horizontal_bits} (horizontals on "
                         "DShot)"})
        gains = [self.params[name]["value"] or 0.0 for name in STABILISATION
                 if name in self.params]
        if gains and not any(gains):
            rows.append({"name": "Stabilisation", "value": 0, "ok": False,
                         "note": "off (bench profile): before flight load "
                                 "motorblimp-sixmotor-installed.parm"})
        baud = self.params.get("SERIAL4_BAUD")
        if baud is not None and not same_value(baud["value"] or 0.0, 115):
            rows.append({"name": "SERIAL4_BAUD", "value": baud["value"],
                         "ok": False,
                         "note": "the ESP32 bridge runs at 115200: set 115"})
        return rows

    # ---------------------------------------------------------------- state

    def snapshot(self, since: int) -> dict:
        with self._lock:
            now = time.monotonic()
            alive = bool(self.tsys) and now - self.last_hb < 3.0
            return {
                "want": self.want,
                "endpoint": self.endpoint,
                "open": self.conn is not None,
                "status": self.status,
                "vehicle": {
                    "sysid": self.tsys, "alive": alive, "armed": self.armed,
                    "mode": self.mode,
                    "mode_name": MODES.get(self.mode, str(self.mode)),
                },
                "battery": self.battery,
                "attitude": self.attitude,
                "rc": self.rc,
                "servo": self.servo,
                "texts": [t for t in self.texts if t["n"] > since],
                "params": {"rev": self.params_rev, "count": len(self.params),
                           "total": self.param_count,
                           "loading": self.params_loading},
                "watch": {name: self.params[name]["value"]
                          for name in WATCH if name in self.params},
                "motor_outputs": self.motor_outputs(),
                "checks": self._checks(),
                "vtx": {"enabled": self.vtx["enabled"], "ch": self.vtx["ch"],
                        "estop": self.vtx["estop"], "stale": self.vtx["stale"],
                        "owner": self.vtx["owner"]},
                "accel": dict(self.accel),
                "mag": {str(k): v for k, v in self.mag.items()},
            }

    def all_params(self) -> dict:
        with self._lock:
            return {"rev": self.params_rev,
                    "params": [{"name": name, "value": entry["value"],
                                "type": entry["type"]}
                               for name, entry in sorted(self.params.items())]}


class Handler(BaseHTTPRequestHandler):
    link: Link
    page: Path
    preset_dirs: list
    allowed_hosts: set

    def log_message(self, *args) -> None:  # keep the terminal quiet
        pass

    def _send(self, body: bytes, content_type: str, code: int = 200,
              extra=None) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for key, value in (extra or {}).items():
            self.send_header(key, value)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, payload, code: int = 200) -> None:
        self._send(json.dumps(payload).encode(),
                   "application/json; charset=utf-8", code)

    def _local(self) -> bool:
        # The page can spin motors, so refuse anything that is not this
        # page talking to this computer (DNS rebinding, cross-site posts).
        if self.headers.get("Host", "") not in self.allowed_hosts:
            self._json({"ok": False, "error": "foreign host"}, 403)
            return False
        return True

    def _presets(self) -> dict:
        found = {}
        for directory in self.preset_dirs:
            for path in sorted(directory.glob("*.parm")):
                found.setdefault(path.name, path)
        return found

    def do_GET(self) -> None:
        if not self._local():
            return
        url = urlparse(self.path)
        query = parse_qs(url.query)
        if url.path == "/":
            self._send(self.page.read_bytes(), "text/html; charset=utf-8")
        elif url.path == "/api/state":
            since = int(query.get("since", ["0"])[0])
            self._json(self.link.snapshot(since))
        elif url.path == "/api/ports":
            self._json({"ports": serial_ports(),
                        "presets": list(self._presets())})
        elif url.path == "/api/params":
            self._json(self.link.all_params())
        elif url.path == "/api/params/export":
            name = time.strftime("motorblimp-%Y%m%d-%H%M%S.parm")
            self._send(self.link.export().encode(), "text/plain; charset=utf-8",
                       extra={"Content-Disposition":
                              f'attachment; filename="{name}"'})
        elif url.path == "/api/preset":
            path = self._presets().get(query.get("name", [""])[0])
            if path is None:
                self._json({"ok": False, "error": "no such file"}, 404)
            else:
                self._json({"ok": True, "text": path.read_text()})
        else:
            self._json({"ok": False, "error": "not found"}, 404)

    def do_POST(self) -> None:
        if not self._local():
            return
        if self.headers.get("X-Blimp-Console") != "1":
            self._json({"ok": False, "error": "request did not come from the console"}, 403)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length) or b"{}")
        except ValueError:
            self._json({"ok": False, "error": "bad request"}, 400)
            return
        link = self.link
        path = urlparse(self.path).path
        try:
            if path == "/api/connect":
                link.connect(str(body.get("endpoint", "")).strip())
                self._json({"ok": True})
            elif path == "/api/disconnect":
                link.disconnect()
                self._json({"ok": True})
            elif path == "/api/command":
                self._json(link.command(body))
            elif path == "/api/sticks":
                self._json(link.set_sticks(body.get("ch", []),
                                           str(body.get("owner", ""))))
            elif path == "/api/param":
                self._json(link.set_param(str(body["name"]),
                                          float(body["value"])))
            elif path == "/api/params/diff":
                self._json({"ok": True,
                            "items": link.diff(str(body.get("text", "")))})
            elif path == "/api/params/apply":
                results = [link.set_param(str(item["name"]),
                                          float(item["value"]))
                           for item in body.get("items", [])]
                failed = [r for r in results if not r["ok"]]
                link.say(f"Parameters written: {len(results) - len(failed)}"
                         + (f", failed: {len(failed)}" if failed else ""),
                         4 if failed else 6)
                self._json({"ok": not failed, "results": results})
            else:
                self._json({"ok": False, "error": "no such command"}, 404)
        except (KeyError, TypeError, ValueError) as error:
            self._json({"ok": False, "error": f"bad request: {error}"}, 400)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--master", default="",
                        help="MAVLink endpoint; default: first USB serial port")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--target-system", type=int, default=0,
                        help="only talk to the vehicle with this MAV_SYSID")
    parser.add_argument("--port", type=int, default=8765, help="web page port")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    here = Path(__file__).resolve().parent
    endpoint = normalise_endpoint(args.master) or \
        next(iter(serial_ports()), "")
    link = Link(endpoint, args.baud, args.target_system)

    Handler.link = link
    Handler.page = here / "blimp_console.html"
    Handler.preset_dirs = [d for d in (
        here.parent.parent / "ArduMotorBlimp-firmware",
        here.parent / "hardware") if d.is_dir()]
    Handler.allowed_hosts = {f"127.0.0.1:{args.port}", f"localhost:{args.port}"}
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.daemon_threads = True

    link.start()
    address = f"http://127.0.0.1:{args.port}"
    print(f"MotorBlimp console: {address}   (Ctrl+C to stop)")
    print(f"Link: {endpoint or 'no serial port found, choose one on the page'}")
    if not args.no_browser:
        webbrowser.open(address)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        link.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
