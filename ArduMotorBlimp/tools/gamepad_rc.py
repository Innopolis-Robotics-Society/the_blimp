#!/usr/bin/env python3
"""Fly ArduMotorBlimp from a gamepad over MAVLink (no RC transmitter).

The script reads a gamepad on the laptop and sends RC_CHANNELS_OVERRIDE to the
flight controller, which treats it exactly like a transmitter:

    left stick  up/down    -> RC3  forward/backward thrust
    left stick  left/right -> RC4  yaw rate
    right stick up/down    -> RC2  vertical thrust
    right stick left/right -> RC1  roll

Gamepad sticks have little travel, so the response is softened round the
centre (--expo) and thrust is applied gradually (--ramp).  With --triggers
the sticks only choose the direction and the analogue triggers set how hard:
L2 for the left stick (forward/back, yaw), R2 for the right stick (up/down,
roll).

Buttons:

    triangle   arm                           cross   disarm
    circle     cruise M1-M4 (vertical) on/off
    square     cruise M5/M6 (horizontal) on/off
    D-pad      up/down: M1-M4 cruise level;  right/left: M5/M6 cruise level
    R1         emergency stop ON   (the vehicle reports "MotorEStop HIGH")
    L1         emergency stop off  ("MotorEStop LOW")
    Options    altitude hold on/off

Altitude hold keeps the height the airship had when it was switched on,
using the flight controller's barometer and the vertical motors M1-M4; while
it is on, the right stick up/down moves the held height.  Every run writes
althold_<time>.csv with the measured height, for tuning.

Cruise makes the command climb slowly to a fixed level and stay there.  It is
a fixed command, not a regulated speed, so the motors slow a little as the
battery sags.  Disarming or the emergency stop cancel it at once.

The link can be the DroneBridge ESP32 Wi-Fi bridge (default) or the USB cable:

    gamepad_rc.py                                   # ESP32 access point
    gamepad_rc.py --master /dev/cu.usbmodem1101     # USB, for bench checks
    gamepad_rc.py --list                            # show axes/buttons only

Loss of control:

  * Commands stop reaching the vehicle (Wi-Fi drop, laptop asleep, this script
    killed): after RC_FS_TIMEOUT (1 s) the firmware puts every motor in
    neutral.  It stays armed and obeys again as soon as commands return.
  * This script stops hearing the vehicle: it sounds an alarm and cancels
    cruise and altitude hold, so nothing restarts by itself when the link
    comes back.  The sticks stay live.
  * The gamepad disappears: the vehicle is disarmed.
  * Low battery: a warning and an alarm here; the vehicle itself does nothing.

A gamepad on Bluetooth can freeze with a stick value held before the
computer notices; a USB cable does not have that failure.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import subprocess
import sys
import time

# Let SDL deliver joystick events without a focused window.
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import pygame
from pymavlink import mavutil

NEUTRAL_PWM = 1500
PWM_SPAN = 400  # RC1..RC4 are calibrated 1100..1900 on the vehicle
PWM_IGNORE = 65535  # leave this channel to the real receiver, if any
SEND_HZ = 25.0
GCS_SYSID = 255  # must match MAV_GCS_SYSID on the vehicle (default 255)
FORCE_ARM_MAGIC = 21196  # MAV_CMD_COMPONENT_ARM_DISARM param2: bypass checks

# pygame 2 / SDL2 layout of a PS5 DualSense.  Check with --list if another
# gamepad is used.
DEFAULT_AXES = {"yaw": 0, "forward": 1, "roll": 2, "vertical": 3}
# SDL's DualSense layout (check with --list): cross, circle, square, triangle,
# L1, R1, D-pad up, down, left, right.
DEFAULT_BUTTONS = {"disarm": 0, "cruise_vertical": 1, "cruise_forward": 2,
                   "arm": 3, "estop_off": 9, "estop_on": 10,
                   "vertical_more": 11, "vertical_less": 12,
                   "forward_less": 13, "forward_more": 14,
                   "althold": 6}  # Options
CRUISE_STEP = 0.01
CRUISE_MOTORS = {"vertical": "M1-M4", "forward": "M5/M6"}
DEFAULT_TRIGGERS = {"left": 4, "right": 5}  # L2, R2
DIRECTION_THRESHOLD = 0.3  # stick deflection that counts as a direction
RC_DEADZONE = 30  # us, RC2_DZ on the vehicle
BARO_STALE = 1.5  # s without a pressure reading before altitude hold drops out
LINK_LOST_AFTER = 2.5  # s without a vehicle heartbeat (they come at 1 Hz)
ALARM_SOUND = "/System/Library/Sounds/Sosumi.aiff"  # macOS; else the bell


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--master", default="udpout:192.168.2.1:14550",
                        help="MAVLink endpoint (default: DroneBridge ESP32 AP)")
    parser.add_argument("--baud", type=int, default=115200,
                        help="baud rate when --master is a serial port")
    parser.add_argument("--target-system", type=int, default=0,
                        help="only talk to the vehicle with this MAV_SYSID "
                             "(0 = first vehicle heard); set it when several "
                             "airships share one network")
    parser.add_argument("--joystick", type=int, default=0, help="gamepad index")
    parser.add_argument("--list", action="store_true",
                        help="print live axes and buttons, send nothing")
    parser.add_argument("--deadzone", type=float, default=0.08,
                        help="stick deadzone, fraction of full travel")
    parser.add_argument("--scale", type=float, default=1.0,
                        help="overall stick scale 0..1 (thrust limits stay in "
                             "MAN_FWD_MAX/MAN_UP_MAX on the vehicle)")
    parser.add_argument("--expo", type=float, default=0.5,
                        help="0 = linear sticks, 1 = very soft round the centre")
    parser.add_argument("--ramp", type=float, default=0.6,
                        help="seconds to go from neutral to full command; "
                             "easing off is always immediate (0 = no ramp)")
    parser.add_argument("--triggers", action="store_true",
                        help="sticks choose the direction, L2/R2 set the power")
    for name, index in DEFAULT_TRIGGERS.items():
        parser.add_argument(f"--{name}-trigger-axis", type=int, default=index)
    parser.add_argument("--cruise-vertical", type=float, default=0.3,
                        help="starting cruise command 0..1 for M1-M4")
    parser.add_argument("--cruise-forward", type=float, default=0.4,
                        help="starting cruise command 0..1 for M5/M6 (those "
                             "ESCs only start above about 0.3)")
    parser.add_argument("--cruise-ramp", type=float, default=5.0,
                        help="seconds to climb from neutral to the cruise level")
    parser.add_argument("--force-arm", action="store_true",
                        help="triangle arms even when the pre-arm checks "
                             "fail (for example 'Gyros not calibrated')")
    parser.add_argument("--batt-warn", type=float, default=7.0,
                        help="battery volts for a warning (2S: 3.5 V a cell)")
    parser.add_argument("--batt-critical", type=float, default=6.6,
                        help="battery volts for a repeating alarm (2S: 3.3 V "
                             "a cell)")
    parser.add_argument("--alt-p", type=float, default=0.5,
                        help="altitude hold: vertical command per metre of error")
    parser.add_argument("--alt-d", type=float, default=0.8,
                        help="altitude hold: command per m/s of climb rate")
    parser.add_argument("--alt-i", type=float, default=0.05,
                        help="altitude hold: command per metre-second of error "
                             "(trims out an airship that is heavy or light)")
    parser.add_argument("--alt-limit", type=float, default=0.6,
                        help="altitude hold: largest vertical command 0..1")
    parser.add_argument("--alt-climb", type=float, default=0.3,
                        help="altitude hold: m/s the held height moves at "
                             "full right stick")
    for name, index in DEFAULT_AXES.items():
        parser.add_argument(f"--{name}-axis", type=int, default=index)
    parser.add_argument("--invert", default="forward,vertical",
                        help="comma list of axes to invert; gamepads report "
                             "stick-up as negative (default: forward,vertical)")
    for name, index in DEFAULT_BUTTONS.items():
        parser.add_argument(f"--{name.replace('_', '-')}-button", type=int,
                            default=index)
    args = parser.parse_args()
    args.invert = {item.strip() for item in args.invert.split(",") if item.strip()}
    unknown = args.invert - set(DEFAULT_AXES)
    if unknown:
        parser.error(f"--invert: unknown axes {sorted(unknown)}")
    if not 0.0 < args.scale <= 1.0:
        parser.error("--scale must be in (0, 1]")
    if not 0.0 <= args.expo <= 1.0:
        parser.error("--expo must be in 0..1")
    if not 0.0 <= args.cruise_vertical <= 1.0 or \
            not 0.0 <= args.cruise_forward <= 1.0 or args.cruise_ramp <= 0:
        parser.error("cruise levels must be in 0..1 and --cruise-ramp positive")
    return args


def open_joystick(index: int) -> pygame.joystick.Joystick:
    pygame.init()
    pygame.joystick.init()
    count = pygame.joystick.get_count()
    if count == 0:
        raise SystemExit("No gamepad found. Connect it and retry.")
    if index >= count:
        raise SystemExit(f"Gamepad {index} not found ({count} connected).")
    joystick = pygame.joystick.Joystick(index)
    joystick.init()
    print(f"Gamepad: {joystick.get_name()} "
          f"({joystick.get_numaxes()} axes, {joystick.get_numbuttons()} buttons)",
          flush=True)
    return joystick


def list_inputs(joystick: pygame.joystick.Joystick) -> None:
    print("Move sticks and press buttons; Ctrl+C to stop.")
    try:
        while True:
            pygame.event.pump()
            axes = " ".join(f"a{i}={joystick.get_axis(i):+.2f}"
                            for i in range(joystick.get_numaxes()))
            buttons = [i for i in range(joystick.get_numbuttons())
                       if joystick.get_button(i)]
            print(f"\r{axes}  buttons={buttons}      ", end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()


def shape(value: float, deadzone: float, expo: float) -> float:
    """Stick position -1..1 to a command -1..1, softer round the centre."""
    if abs(value) <= deadzone:
        return 0.0
    # Rescale so the output starts from zero at the edge of the deadzone.
    sign = 1.0 if value > 0 else -1.0
    magnitude = (min(abs(value), 1.0) - deadzone) / (1.0 - deadzone)
    return sign * ((1.0 - expo) * magnitude + expo * magnitude ** 3)


def slew(current: float, target: float, step: float) -> float:
    """Move towards the target by at most `step`; never delay easing off."""
    if step <= 0:
        return target
    if current * target < 0:
        current = 0.0  # reversing: drop to neutral first
    if abs(target) <= abs(current):
        return target
    return current + max(-step, min(step, target - current))


def approach(current: float, goal: float, step: float) -> float:
    """Move towards the goal by at most `step`, in either direction."""
    return current + max(-step, min(step, goal - current))


def to_pwm(command: float) -> int:
    return int(round(NEUTRAL_PWM + max(-1.0, min(1.0, command)) * PWM_SPAN))


class Alarm:
    """A sound on the laptop that repeats while something is wrong."""

    def __init__(self) -> None:
        self._next = 0.0

    def sound(self, now: float, every: float) -> None:
        if now < self._next:
            return
        self._next = now + every
        sys.stdout.write("\a")
        sys.stdout.flush()
        if os.path.exists(ALARM_SOUND):
            try:
                subprocess.Popen(["afplay", ALARM_SOUND],
                                 stdout=subprocess.DEVNULL,
                                 stderr=subprocess.DEVNULL)
            except OSError:
                pass


class AltitudeHold:
    """Hold a barometric height with the vertical motors.

    The height is the pressure change since the script started, so only
    differences mean anything.  The filtering runs all the time, so the status
    line shows the barometer even while the hold is off.
    """

    METRES_PER_HPA = 8.43  # near sea level; an error here only scales the gains

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.on = False
        self.reference = None  # hPa at the first reading
        self.height = 0.0
        self.rate = 0.0
        self.target = 0.0
        self.integral = 0.0
        self.output = 0.0
        self._sample_time = 0.0

    def ready(self) -> bool:
        return self.reference is not None

    def feed(self, pressure, sample_time: float) -> None:
        """Take a new SCALED_PRESSURE reading (hPa)."""
        if pressure is None or sample_time == self._sample_time:
            return
        if self.reference is None:
            self.reference = pressure
            self._sample_time = sample_time
            return
        dt = min(max(sample_time - self._sample_time, 1e-3), 1.0)
        self._sample_time = sample_time
        raw = (self.reference - pressure) * self.METRES_PER_HPA
        # The barometer is noisy: 0.4 s on the height, 0.8 s on its rate.
        filtered = self.height + min(1.0, dt / 0.4) * (raw - self.height)
        self.rate += min(1.0, dt / 0.8) * ((filtered - self.height) / dt - self.rate)
        self.height = filtered

    def engage(self) -> None:
        self.on = True
        self.target = self.height
        self.integral = 0.0

    def command(self, dt: float, stick: float) -> float:
        """Vertical command -1..1; `stick` (-1..1) moves the held height."""
        args = self.args
        self.target += stick * args.alt_climb * dt
        error = self.target - self.height
        unclamped = args.alt_p * error - args.alt_d * self.rate + self.integral
        # Stop integrating while the output is against its limit.
        if abs(unclamped) < args.alt_limit or unclamped * error < 0:
            self.integral += args.alt_i * error * dt
            self.integral = max(-0.4, min(0.4, self.integral))
        self.output = max(-args.alt_limit, min(args.alt_limit, unclamped))
        return self.output


def past_deadzone(command: float) -> float:
    """Stick fraction that makes the vehicle see `command`.

    The vehicle ignores the first RC_DEADZONE microseconds either side of
    centre.  A stick simply has a dead spot there, but a controller would
    drift inside it, so its small corrections are lifted past it.
    """
    if abs(command) < 0.005:
        return 0.0
    sign = 1.0 if command > 0 else -1.0
    return sign * (abs(command) * (PWM_SPAN - RC_DEADZONE) + RC_DEADZONE) / PWM_SPAN


class Trigger:
    """An analogue trigger: 0 released .. 1 fully pressed."""

    def __init__(self, joystick: pygame.joystick.Joystick, index: int) -> None:
        self.joystick = joystick
        self.index = index
        self.moved = False

    def amount(self) -> float:
        if self.index >= self.joystick.get_numaxes():
            return 0.0
        value = self.joystick.get_axis(self.index)
        # SDL reports 0 (half way) until the trigger has moved for the first
        # time; that must not be read as half throttle.
        if value != 0.0:
            self.moved = True
        return (value + 1.0) / 2.0 if self.moved else 0.0


def stick_targets(args: argparse.Namespace, axis, triggers) -> dict:
    """Wanted command -1..1 for every control axis."""
    if not args.triggers:
        return {name: shape(axis(name), args.deadzone, args.expo)
                for name in DEFAULT_AXES}
    targets = {}
    for across, along, trigger in (("yaw", "forward", triggers["left"]),
                                   ("roll", "vertical", triggers["right"])):
        x, y = axis(across), axis(along)
        length = math.hypot(x, y)
        if length < DIRECTION_THRESHOLD:
            x = y = 0.0
        else:
            x, y = x / length, y / length  # direction only
        power = shape(trigger.amount(), 0.03, args.expo)
        targets[across] = x * power
        targets[along] = y * power
    return targets


class Vehicle:
    def __init__(self, master: str, baud: int, wanted_system: int = 0) -> None:
        self.wanted_system = wanted_system
        self.link = mavutil.mavlink_connection(
            master, baud=baud, source_system=GCS_SYSID,
            source_component=mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER)
        self.armed = False
        self.foreign_systems = set()
        self.last_heartbeat = 0.0
        self.target_system = 0
        self.target_component = 0
        self.pressure = None  # hPa, the flight controller's barometer
        self.pressure_time = 0.0
        self.voltage = None  # V, smoothed; None while only USB powers it
        self._next_request = 0.0

    def request_pressure(self) -> None:
        """Ask for the barometer at 10 Hz and the battery at 1 Hz.

        Repeated while nothing arrives, which also covers a reboot.
        """
        now = time.monotonic()
        if not self.target_system or now < self._next_request or \
                now - self.pressure_time < 2.0:
            return
        self._next_request = now + 3.0
        for message_id, period_us in (
                (mavutil.mavlink.MAVLINK_MSG_ID_SCALED_PRESSURE, 100000),
                (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 1000000)):
            self.link.mav.command_long_send(
                self.target_system, self.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                message_id, period_us, 0, 0, 0, 0, 0)

    def send_gcs_heartbeat(self) -> None:
        self.link.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, 0)

    def wait_for_vehicle(self, timeout: float = 30.0) -> None:
        print(f"Connecting to {self.link.address if hasattr(self.link, 'address') else 'vehicle'} ...")
        deadline = time.monotonic() + timeout
        next_heartbeat = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_heartbeat:
                # A UDP bridge only starts forwarding once we have sent to it.
                self.send_gcs_heartbeat()
                next_heartbeat = now + 1.0
            self.poll()
            if self.target_system:
                print(f"Vehicle found: system {self.target_system}", flush=True)
                return
            time.sleep(0.05)
        raise SystemExit("No heartbeat from the vehicle. Check the link, the "
                         "UART pins/baud on the ESP32 and SERIAL4_PROTOCOL/BAUD.")

    def poll(self) -> None:
        while True:
            message = self.link.recv_match(blocking=False)
            if message is None:
                return
            kind = message.get_type()
            if kind == "HEARTBEAT":
                if message.type == mavutil.mavlink.MAV_TYPE_GCS:
                    continue
                if message.get_srcComponent() != \
                        mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1:
                    # The DroneBridge ESP32 announces itself with the
                    # vehicle's system id (component "telemetry radio", never
                    # armed).  Taking it for the vehicle would address every
                    # command to the bridge instead of the flight controller.
                    continue
                if self.wanted_system and \
                        message.get_srcSystem() != self.wanted_system:
                    if message.get_srcSystem() not in self.foreign_systems:
                        self.foreign_systems.add(message.get_srcSystem())
                        print(f"\nIgnoring vehicle {message.get_srcSystem()} "
                              f"(want {self.wanted_system})", flush=True)
                    continue
                if not self.target_system:
                    self.target_system = message.get_srcSystem()
                    self.target_component = message.get_srcComponent()
                if message.get_srcSystem() == self.target_system:
                    self.last_heartbeat = time.monotonic()
                    self.armed = bool(
                        message.base_mode
                        & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif kind == "STATUSTEXT":
                print(f"\nAP: {message.text}")
            elif kind == "SCALED_PRESSURE" and \
                    message.get_srcSystem() == self.target_system:
                self.pressure = message.press_abs
                self.pressure_time = time.monotonic()
            elif kind == "SYS_STATUS" and \
                    message.get_srcSystem() == self.target_system:
                volts = message.voltage_battery / 1000.0
                if message.voltage_battery == 65535 or volts < 3.0:
                    self.voltage = None
                elif self.voltage is None:
                    self.voltage = volts
                else:  # motors pull the voltage down for a moment
                    self.voltage += 0.3 * (volts - self.voltage)

    def send_rc(self, roll: int, vertical: int, forward: int, yaw: int,
                estop: bool) -> None:
        # RC5 (arm switch) is left alone; arming goes through the command below.
        channels = [roll, vertical, forward, yaw, PWM_IGNORE,
                    2000 if estop else 1000, PWM_IGNORE, PWM_IGNORE]
        self.link.mav.rc_channels_override_send(
            self.target_system, self.target_component, *channels)

    def release_rc(self) -> None:
        self.link.mav.rc_channels_override_send(
            self.target_system, self.target_component, *([0] * 8))

    def arm(self, arm: bool, force: bool = False) -> None:
        self.link.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1 if arm else 0, FORCE_ARM_MAGIC if force else 0, 0, 0, 0, 0, 0)


def fly(args: argparse.Namespace, joystick: pygame.joystick.Joystick) -> None:
    vehicle = Vehicle(args.master, args.baud, args.target_system)
    vehicle.wait_for_vehicle()

    button_names = {getattr(args, f"{name}_button"): name
                    for name in DEFAULT_BUTTONS}
    button_names = {button: action for button, action in button_names.items()
                    if 0 <= button < joystick.get_numbuttons()}
    print("Triangle = arm, Cross = disarm, R1 = emergency stop ON, "
          "L1 = stop off, Ctrl+C = disarm and quit.")
    print("Circle = cruise M1-M4, Square = cruise M5/M6 "
          f"({args.cruise_ramp:g} s ramp). D-pad up/down = M1-M4 level, "
          "right/left = M5/M6 level.")
    print("Options = altitude hold on/off (barometer); the right stick then "
          "moves the held height.")
    if args.force_arm:
        print("FORCE ARM: triangle skips the pre-arm checks.")
    print("Sticks choose the direction; L2 powers the left stick, R2 the "
          "right stick." if args.triggers else
          "Sticks give direction and power.")

    estop = False
    previous = {button: False for button in button_names}
    period = 1.0 / SEND_HZ
    next_send = 0.0
    next_heartbeat = 0.0
    next_status = 0.0

    def axis(name: str) -> float:
        value = joystick.get_axis(getattr(args, f"{name}_axis"))
        return -value if name in args.invert else value

    triggers = {name: Trigger(joystick, getattr(args, f"{name}_trigger_axis"))
                for name in DEFAULT_TRIGGERS}
    command = {name: 0.0 for name in DEFAULT_AXES}
    ramp_step = period / args.ramp if args.ramp > 0 else 0.0
    alarm = Alarm()
    link_was_ok = True
    next_battery_note = 0.0
    battery_level = 0  # 0 fine, 1 low, 2 critical
    altitude = AltitudeHold(args)
    log_name = time.strftime("althold_%Y%m%d_%H%M%S.csv")
    log_file = open(log_name, "w", newline="")
    log = csv.writer(log_file)
    log.writerow(["t", "height_m", "rate_mps", "target_m", "hold", "command",
                  "vertical_pwm", "armed"])
    started = time.monotonic()
    next_log = 0.0
    print(f"Barometer log: {log_name}")
    # Two independent cruises; "now" is the part already ramped in.
    cruise = {name: {"on": False, "now": 0.0,
                     "level": getattr(args, f"cruise_{name}")}
              for name in CRUISE_MOTORS}

    try:
        while True:
            pygame.event.pump()
            now = time.monotonic()
            vehicle.poll()

            if pygame.joystick.get_count() == 0:
                print("\nGamepad lost: disarming.")
                vehicle.arm(False)
                return

            for button, action in button_names.items():
                pressed = bool(joystick.get_button(button))
                if pressed and not previous[button]:
                    if action == "arm":
                        estop = False
                        vehicle.arm(True, args.force_arm)
                    elif action == "disarm":
                        vehicle.arm(False)
                    elif action in ("estop_on", "estop_off"):
                        # Two buttons rather than a toggle: pressing stop
                        # twice must never release it.
                        estop = action == "estop_on"
                        print(f"\nEmergency stop {'ON' if estop else 'off'}")
                    elif action == "althold":
                        if altitude.on:
                            altitude.on = False
                            print("\nAltitude hold off")
                        elif not vehicle.armed or not altitude.ready():
                            print("\nAltitude hold needs the vehicle armed "
                                  "and a barometer reading.")
                        else:
                            altitude.engage()
                            cruise["vertical"]["on"] = False
                            print(f"\nAltitude hold ON at "
                                  f"{altitude.height:+.2f} m")
                    elif action.startswith("cruise_"):
                        name = action[len("cruise_"):]
                        if not vehicle.armed:
                            print("\nCruise needs the vehicle armed first.")
                        else:
                            cruise[name]["on"] = not cruise[name]["on"]
                            print(f"\nCruise {CRUISE_MOTORS[name]} "
                                  f"{'ON' if cruise[name]['on'] else 'off'}, "
                                  f"level {cruise[name]['level']:.2f}")
                    else:
                        name, direction = action.split("_")
                        change = CRUISE_STEP if direction == "more" \
                            else -CRUISE_STEP
                        cruise[name]["level"] = max(
                            0.0, min(1.0, cruise[name]["level"] + change))
                        print(f"\nCruise {CRUISE_MOTORS[name]} level "
                              f"{cruise[name]['level']:.2f}")
                previous[button] = pressed

            if now >= next_heartbeat:
                vehicle.send_gcs_heartbeat()
                next_heartbeat = now + 1.0

            if now >= next_send:
                targets = stick_targets(args, axis, triggers)
                for name in command:
                    command[name] = slew(command[name],
                                         targets[name] * args.scale, ramp_step)
                vehicle.request_pressure()
                link_ok = now - vehicle.last_heartbeat < LINK_LOST_AFTER
                if not link_ok:
                    if link_was_ok:
                        print("\nLINK LOST. The vehicle puts its motors in "
                              "neutral after 1 s without commands. Cruise "
                              "and altitude hold are cancelled.")
                    # Nothing may restart by itself when the link returns.
                    for state in cruise.values():
                        state["on"] = False
                        state["now"] = 0.0
                    altitude.on = False
                    alarm.sound(now, 2.0)
                elif not link_was_ok:
                    print("\nLink is back. Cruise and altitude hold stay off "
                          "until switched on again.")
                link_was_ok = link_ok
                if link_ok and vehicle.voltage is not None and \
                        vehicle.voltage < args.batt_warn:
                    critical = vehicle.voltage < args.batt_critical
                    level = 2 if critical else 1
                    if critical:
                        alarm.sound(now, 3.0)
                    # Say it at once when it gets worse, then keep reminding.
                    if level > battery_level or now >= next_battery_note:
                        next_battery_note = now + (10.0 if critical else 30.0)
                        if not critical:
                            alarm.sound(now, 0.0)
                        print(f"\nBATTERY {'CRITICAL' if critical else 'low'}: "
                              f"{vehicle.voltage:.2f} V"
                              + (" - land now." if critical else "."))
                    battery_level = level
                elif vehicle.voltage is not None:
                    battery_level = 0
                altitude.feed(vehicle.pressure, vehicle.pressure_time)
                if altitude.on and (
                        not vehicle.armed or estop or
                        now - vehicle.pressure_time > BARO_STALE):
                    altitude.on = False
                    print("\nAltitude hold off: disarmed, stopped or no "
                          "barometer data.")
                values = dict(command)
                if altitude.on:
                    # The hold owns the vertical motors; the stick only moves
                    # the height it holds.
                    cruise["vertical"]["on"] = False
                    cruise["vertical"]["now"] = 0.0
                    values["vertical"] = past_deadzone(
                        altitude.command(period, command["vertical"]))
                for name, state in cruise.items():
                    if not vehicle.armed or estop:
                        # A stop is never gradual, and cruise must not resume
                        # by itself on the next arming.
                        state["on"] = False
                        state["now"] = 0.0
                    else:
                        state["now"] = approach(
                            state["now"], state["level"] if state["on"] else 0.0,
                            period * max(state["level"], CRUISE_STEP)
                            / args.cruise_ramp)
                    values[name] += state["now"]
                pwm = {name: to_pwm(value) for name, value in values.items()}
                vehicle.send_rc(pwm["roll"], pwm["vertical"], pwm["forward"],
                                pwm["yaw"], estop)
                next_send = now + period
                if now >= next_status:
                    print(f"\r{'ARMED   ' if vehicle.armed else 'disarmed'} "
                          f"link={'ok ' if link_ok else 'LOST'} "
                          + (f"{vehicle.voltage:.2f}V " if vehicle.voltage
                             else "") +
                          f"fwd={pwm['forward']} up={pwm['vertical']} "
                          f"roll={pwm['roll']} yaw={pwm['yaw']} "
                          f"{'E-STOP' if estop else '      '} "
                          + "".join(
                              f"{CRUISE_MOTORS[name]}={state['now']:.2f} "
                              if state["on"] or state["now"] else " " * 11
                              for name, state in cruise.items())
                          + (f"alt {altitude.height:+.2f} m"
                             if altitude.ready() else "alt ?")
                          + (f" HOLD {altitude.target:+.2f}" if altitude.on
                             else " " * 11),
                          end="", flush=True)
                    next_status = now + 0.2
                if now >= next_log and altitude.ready():
                    next_log = now + 0.1
                    log.writerow([f"{now - started:.2f}",
                                  f"{altitude.height:.3f}",
                                  f"{altitude.rate:.3f}",
                                  f"{altitude.target:.3f}", int(altitude.on),
                                  f"{altitude.output if altitude.on else 0.0:.3f}",
                                  pwm["vertical"], int(vehicle.armed)])

            time.sleep(0.005)
    except KeyboardInterrupt:
        print("\nStopping: neutral, disarm, release RC.")
    finally:
        # Neutral sticks and a disarm first, then hand the channels back.  The
        # emergency stop is released so it does not stay latched afterwards.
        for _ in range(5):
            vehicle.send_rc(NEUTRAL_PWM, NEUTRAL_PWM, NEUTRAL_PWM, NEUTRAL_PWM,
                            False)
            vehicle.arm(False)
            time.sleep(0.05)
        vehicle.release_rc()
        log_file.close()


def main() -> int:
    args = parse_args()
    joystick = open_joystick(args.joystick)
    if args.list:
        list_inputs(joystick)
        return 0
    fly(args, joystick)
    return 0


if __name__ == "__main__":
    sys.exit(main())
