#!/usr/bin/env python3
"""Fly ArduMotorBlimp round an ellipse from UWB positions, without a compass.

The laptop reads the airship's position from a Nooploop LinkTrack node
(console, anchor or tag) plugged into USB, and steers by sending the same
stick commands a transmitter would: forward thrust to hold a slow speed,
plus yaw.  There is no compass: the heading is the autopilot's gyro yaw,
whose zero is taken from the direction of travel during a short straight run
at the start.  The UWB tag only needs power, not a wire to the flight
controller.  The firmware stays in MANUAL mode.

    ellipse_pilot.py --uwb /dev/cu.usbserial-XXXX --list
        show the tags and their coordinates; nothing is sent to the vehicle

    ellipse_pilot.py --uwb /dev/cu.usbserial-XXXX --master udpout:IP:14550 \\
        --center 3.0 2.5 --axes 2.0 1.2 --arm

Coordinates are metres in the LinkTrack frame, exactly as NAssistant shows
them.  Close NAssistant first: only one program can hold the serial port.

Ctrl+C stops: neutral sticks, disarm (if this script armed), controls released.
A lost UWB fix, a lost vehicle link or leaving the fence puts the sticks in
neutral.  If this script dies the overrides stop and the firmware's RC
failsafe (RC_FS_TIMEOUT) does the same.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import random
import sys
import time
from collections import Counter, deque

os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

mavlink = mavutil.mavlink

GCS_SYSID = 255  # must match MAV_GCS_SYSID on the vehicle (default 255)
NEUTRAL = 1500
PWM_SPAN = 400  # RC1..RC4 are calibrated 1100..1900 on the vehicle
PWM_IGNORE = 65535  # leave the channel to the real receiver
PWM_RELEASE = 0  # hand an overridden channel back to the receiver
FORCE_MAGIC = 21196  # MAV_CMD_COMPONENT_ARM_DISARM param2: bypass checks
TICK = 0.05

UWB_BAUD = 921600  # LinkTrack factory default
UWB_STALE = 1.0  # s without a fix before the sticks go neutral
UWB_INVALID = 8000.0  # LinkTrack reports about -8388 m when it has no fix
UWB_JUMP = 2.0  # m; a larger step within JUMP_WINDOW is an outlier
JUMP_WINDOW = 0.3
LINK_STALE = 3.0  # s without a vehicle heartbeat

PROBE_TURN = math.radians(25.0)  # course change that settles the yaw sign
STRAIGHT_MIN = 3.0  # s of straight flight before the heading is taken
STRAIGHT_TIMEOUT = 20.0
PROBE_TIMEOUT = 12.0


def wrap(angle: float) -> float:
    """Wrap an angle to -pi..pi."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


# ------------------------------------------------------------------ LinkTrack

class NLinkParser:
    """Stream parser for the LinkTrack frames that carry tag coordinates.

    Layouts follow Nooploop's published nlink_unpack sources:
      55 00  Anchor_Frame0  896 bytes, ends in EE, 30 slots of 27 bytes
      55 01  Tag_Frame0     128 bytes, checksum, the node's own position
      55 03  Node_Frame1    length in bytes 2-3, checksum, 20-byte nodes
      55 04  Node_Frame2    length in bytes 2-3, checksum, own position at 13
    Positions are little-endian signed 24-bit millimetres.
    """

    NAMES = {0x00: "Anchor_Frame0", 0x01: "Tag_Frame0",
             0x03: "Node_Frame1", 0x04: "Node_Frame2"}
    FIXED = {0x00: 896, 0x01: 128}

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.frames: Counter = Counter()
        self.rejected = 0

    @staticmethod
    def _position(frame: bytes, offset: int):
        return tuple(
            int.from_bytes(frame[offset + 3 * i:offset + 3 * i + 3],
                           "little", signed=True) / 1000.0
            for i in range(3))

    def _decode(self, mark: int, frame: bytes):
        if mark == 0x00:
            for slot in range(30):
                offset = 2 + slot * 27
                if frame[offset] != 0xFF:
                    yield frame[offset], self._position(frame, offset + 2)
        elif mark == 0x01:
            yield frame[2], self._position(frame, 4)
        elif mark == 0x03:
            count = frame[26]
            if 27 + count * 20 + 1 <= len(frame):
                for node in range(count):
                    offset = 27 + node * 20
                    yield frame[offset + 1], self._position(frame, offset + 2)
        elif mark == 0x04 and len(frame) >= 23:
            yield frame[5], self._position(frame, 13)

    def feed(self, data: bytes) -> list:
        """Return [(tag id, (x, y, z)), ...] decoded from the new bytes."""
        self.buffer += data
        fixes = []
        while True:
            start = self.buffer.find(0x55)
            if start < 0:
                self.buffer.clear()
                break
            del self.buffer[:start]
            if len(self.buffer) < 4:
                break
            mark = self.buffer[1]
            if mark in self.FIXED:
                length = self.FIXED[mark]
            elif mark in self.NAMES:
                length = self.buffer[2] | self.buffer[3] << 8
                # The node count must agree with the length; checking it as
                # soon as it has arrived stops a stray "55 03" in the data
                # from swallowing the real frames that follow.
                count_at, fixed, per_node = \
                    (26, 28, 20) if mark == 0x03 else (118, 120, 13)
                if not fixed <= length <= 2048 or (
                        len(self.buffer) > count_at and
                        length != fixed + self.buffer[count_at] * per_node):
                    del self.buffer[:1]
                    continue
            else:
                del self.buffer[:1]
                continue
            if len(self.buffer) < length:
                break
            frame = bytes(self.buffer[:length])
            good = frame[-1] == 0xEE if mark == 0x00 else \
                sum(frame[:-1]) & 0xFF == frame[-1]
            if not good:
                self.rejected += 1
                del self.buffer[:1]
                continue
            del self.buffer[:length]
            self.frames[self.NAMES[mark]] += 1
            for tag, position in self._decode(mark, frame):
                if all(abs(value) < UWB_INVALID for value in position):
                    fixes.append((tag, position))
        return fixes


class LinkTrackSource:
    """Tag positions from a LinkTrack node on a serial port."""

    def __init__(self, port: str, baud: int) -> None:
        import serial  # pyserial, installed with pymavlink
        self.port = serial.Serial(port, baud, timeout=0)
        self.parser = NLinkParser()

    def poll(self, _vehicle) -> list:
        data = self.port.read(4096)
        return self.parser.feed(data) if data else []

    def describe(self) -> str:
        frames = ", ".join(f"{name} x{count}"
                           for name, count in self.parser.frames.items())
        return frames or "no LinkTrack frames yet"


class MavlinkSource:
    """The vehicle's own position estimate; for the simulator only."""

    def __init__(self, noise: float) -> None:
        self.noise = noise  # m, to make the clean estimate look like UWB
        self.pending = []

    def poll(self, _vehicle) -> list:
        fixes, self.pending = self.pending, []
        if self.noise > 0:
            fixes = [(tag, tuple(value + random.gauss(0.0, self.noise)
                                 for value in position))
                     for tag, position in fixes]
        return fixes

    def describe(self) -> str:
        return "LOCAL_POSITION_NED from the vehicle"


# ------------------------------------------------------------------- geometry

class Ellipse:
    def __init__(self, cx: float, cy: float, a: float, b: float,
                 angle_deg: float, reverse: bool) -> None:
        self.cx, self.cy, self.a, self.b = cx, cy, a, b
        self.cos = math.cos(math.radians(angle_deg))
        self.sin = math.sin(math.radians(angle_deg))
        self.direction = -1.0 if reverse else 1.0

    def point(self, phi: float):
        u, v = self.a * math.cos(phi), self.b * math.sin(phi)
        return (self.cx + u * self.cos - v * self.sin,
                self.cy + u * self.sin + v * self.cos)

    def param(self, x: float, y: float) -> float:
        """Parameter of the ellipse point radially nearest to (x, y)."""
        dx, dy = x - self.cx, y - self.cy
        u = dx * self.cos + dy * self.sin
        v = -dx * self.sin + dy * self.cos
        return math.atan2(v / self.b, u / self.a)

    def carrot(self, x: float, y: float, lookahead: float):
        """Point `lookahead` metres further along the path, and its phi."""
        phi = self.param(x, y)
        metres_per_radian = math.hypot(self.a * math.sin(phi),
                                       self.b * math.cos(phi))
        step = min(lookahead / max(metres_per_radian, 1e-3), 1.2)
        return self.point(phi + self.direction * step), phi

    def off_track(self, x: float, y: float) -> float:
        px, py = self.point(self.param(x, y))
        return math.hypot(x - px, y - py)


class Track:
    """Recent fixes fitted with a straight line: position, speed, course."""

    def __init__(self, window: float) -> None:
        self.window = window
        self.samples: deque = deque()

    def add(self, t: float, x: float, y: float) -> bool:
        if self.samples:
            last_t, last_x, last_y = self.samples[-1]
            if t - last_t < JUMP_WINDOW and \
                    math.hypot(x - last_x, y - last_y) > UWB_JUMP:
                return False  # a UWB outlier, not a real move
        self.samples.append((t, x, y))
        while self.samples and t - self.samples[0][0] > self.window:
            self.samples.popleft()
        return True

    def age(self, now: float) -> float:
        return now - self.samples[-1][0] if self.samples else float("inf")

    def estimate(self):
        """(x, y, vx, vy) at the latest fix, or None with too little data."""
        count = len(self.samples)
        if count < 4 or \
                self.samples[-1][0] - self.samples[0][0] < 0.4 * self.window:
            return None
        mean_t = sum(s[0] for s in self.samples) / count
        mean_x = sum(s[1] for s in self.samples) / count
        mean_y = sum(s[2] for s in self.samples) / count
        spread = sum((s[0] - mean_t) ** 2 for s in self.samples)
        if spread < 1e-6:
            return None
        vx = sum((s[0] - mean_t) * (s[1] - mean_x) for s in self.samples) / spread
        vy = sum((s[0] - mean_t) * (s[2] - mean_y) for s in self.samples) / spread
        ahead = self.samples[-1][0] - mean_t
        return mean_x + vx * ahead, mean_y + vy * ahead, vx, vy


# -------------------------------------------------------------------- vehicle

class Vehicle:
    def __init__(self, master: str, baud: int, wanted_system: int) -> None:
        self.link = mavutil.mavlink_connection(
            master, baud=baud, source_system=GCS_SYSID,
            source_component=mavlink.MAV_COMP_ID_MISSIONPLANNER)
        self.wanted_system = wanted_system
        self.target_system = 0
        self.target_component = 0
        self.armed = False
        self.last_heartbeat = 0.0
        self.pressure = None  # hPa
        self.yaw = None  # rad, the autopilot's own yaw angle
        self._next_heartbeat = 0.0

    def poll(self, mav_source) -> None:
        now = time.monotonic()
        if now >= self._next_heartbeat:
            # A UDP bridge only starts forwarding once we have sent to it.
            self.link.mav.heartbeat_send(
                mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self._next_heartbeat = now + 1.0
        while True:
            message = self.link.recv_match(blocking=False)
            if message is None:
                return
            kind = message.get_type()
            source = message.get_srcSystem()
            if kind == "HEARTBEAT":
                if message.type == mavlink.MAV_TYPE_GCS or \
                        message.get_srcComponent() != mavlink.MAV_COMP_ID_AUTOPILOT1:
                    continue
                if self.wanted_system and source != self.wanted_system:
                    continue
                if not self.target_system:
                    self.target_system = source
                    self.target_component = message.get_srcComponent()
                    self.request(mavlink.MAVLINK_MSG_ID_SCALED_PRESSURE, 10)
                    self.request(mavlink.MAVLINK_MSG_ID_ATTITUDE, 20)
                    if mav_source is not None:
                        self.request(mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 10)
                if source == self.target_system:
                    self.last_heartbeat = now
                    self.armed = bool(message.base_mode &
                                      mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif source != self.target_system:
                continue
            elif kind == "STATUSTEXT":
                print(f"\n    AP: {message.text}")
            elif kind == "SCALED_PRESSURE":
                self.pressure = message.press_abs
            elif kind == "ATTITUDE":
                self.yaw = message.yaw
            elif kind == "LOCAL_POSITION_NED" and mav_source is not None:
                mav_source.pending.append((0, (message.x, message.y, -message.z)))

    def request(self, message_id: int, rate_hz: float) -> None:
        self.link.mav.command_long_send(
            self.target_system, self.target_component,
            mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            message_id, 1e6 / rate_hz, 0, 0, 0, 0, 0)

    def alive(self) -> bool:
        return bool(self.target_system) and \
            time.monotonic() - self.last_heartbeat < LINK_STALE

    def send_sticks(self, forward: float, yaw: float, vertical: float,
                    with_transmitter: bool) -> None:
        """Stick fractions -1..1.  Roll is always centred."""
        def pwm(fraction: float) -> int:
            return int(round(NEUTRAL + clamp(fraction, 1.0) * PWM_SPAN))
        if with_transmitter:
            # The safety pilot keeps roll, up/down, the arm switch and the
            # emergency stop; only forward and yaw are taken over.
            channels = [PWM_IGNORE, PWM_IGNORE, pwm(forward), pwm(yaw),
                        PWM_IGNORE, PWM_IGNORE, PWM_IGNORE, PWM_IGNORE]
        else:
            channels = [NEUTRAL, pwm(vertical), pwm(forward), pwm(yaw),
                        PWM_IGNORE, 1000, PWM_IGNORE, PWM_IGNORE]
        self.link.mav.rc_channels_override_send(
            self.target_system, self.target_component, *channels)

    def release(self) -> None:
        self.link.mav.rc_channels_override_send(
            self.target_system, self.target_component, *([PWM_RELEASE] * 8))

    def arm(self, arm: bool, force: bool = False) -> None:
        self.link.mav.command_long_send(
            self.target_system, self.target_component,
            mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1 if arm else 0, FORCE_MAGIC if force else 0, 0, 0, 0, 0, 0)


# ---------------------------------------------------------------------- pilot

class Pilot:
    """Turns a position track into forward and yaw stick commands."""

    def __init__(self, args, ellipse: Ellipse) -> None:
        self.args = args
        self.ellipse = ellipse
        # yaw_sign: which way a positive yaw stick turns the track in the UWB
        # frame.  frame_sign: how the autopilot's yaw angle maps to an angle
        # in that frame.  Both depend on the frame's handedness.
        self.yaw_sign = float(args.yaw_sign) if args.yaw_sign else 0.0
        self.frame_sign = self.yaw_sign
        self.state = "STRAIGHT"
        self.state_since = None
        self.course_ok_since = None
        self.probe_course = None
        self.probe_turned = 0.0
        self.probe_gyro = None
        self.gyro_turned = 0.0
        self.aligned = None  # (course, autopilot yaw) while flying straight
        self.offset = None
        self.last_phi = None
        self.travelled = 0.0  # radians of ellipse parameter, in path direction
        self.error = 0.0
        self.speed = 0.0

    def laps(self) -> float:
        return self.travelled / (2.0 * math.pi)

    def thrust(self, target_speed: float) -> float:
        """Forward stick that holds a ground speed.

        Thrust alone would leave the speed to the unknown drag; an airship
        that coasts too fast cannot turn tightly enough to stay on the path.
        The stick goes negative (braking) only well above the target, so the
        vehicle is never driven backwards, which would flip its course.
        """
        args = self.args
        stick = args.forward + args.speed_gain * (target_speed - self.speed)
        return max(-args.brake_limit, min(args.forward_limit, stick))

    def heading(self, course, fc_yaw):
        """Where the nose points in the UWB frame, without a compass.

        The autopilot's yaw angle is smooth and immediate but has an
        arbitrary zero.  That zero is fixed once, at the end of the straight
        run: an airship accelerating from rest moves the way its nose points.
        Optionally the UWB course keeps correcting it slowly (--course-blend),
        at the price of a bias while the airship slides sideways in a turn.
        """
        if fc_yaw is None or not self.frame_sign or self.aligned is None:
            return None
        gyro = self.frame_sign * fc_yaw
        if self.offset is None:
            self.offset = wrap(self.aligned[0] - self.frame_sign * self.aligned[1])
        elif course is not None and self.args.course_blend > 0:
            self.offset = wrap(self.offset + TICK / self.args.course_blend *
                               wrap(course - gyro - self.offset))
        return wrap(gyro + self.offset)

    def step(self, now: float, estimate, fc_yaw):
        """Return (forward, yaw) stick fractions for this tick."""
        args = self.args
        if self.state_since is None:
            self.state_since = now
        x, y, vx, vy = estimate
        speed = self.speed = math.hypot(vx, vy)
        course = math.atan2(vy, vx) if speed >= args.min_speed else None

        phi = self.ellipse.param(x, y)
        if self.state == "FOLLOW" and self.last_phi is not None:
            self.travelled += self.ellipse.direction * wrap(phi - self.last_phi)
        self.last_phi = phi

        if self.state == "STRAIGHT":
            # Get moving first: without speed there is no course to steer by.
            if course is None:
                self.course_ok_since = None
            elif self.course_ok_since is None:
                self.course_ok_since = now
            elif now - self.course_ok_since >= 1.0 and \
                    now - self.state_since >= STRAIGHT_MIN:
                if fc_yaw is not None:
                    self.aligned = (course, fc_yaw)
                self._enter("FOLLOW" if self.yaw_sign else "PROBE", now)
                self.probe_course = course
                self.probe_gyro = fc_yaw
            if now - self.state_since > STRAIGHT_TIMEOUT:
                raise SystemExit(
                    "\nThe vehicle is not moving although forward thrust is "
                    "commanded. Check that it is armed, that the motors turn "
                    "and MAN_FWD_MAX.")
            return self.thrust(args.speed), 0.0

        if self.state == "PROBE":
            # Which way does a positive yaw stick turn the track in this
            # frame?  It depends on the frame's handedness, so measure it.
            if course is not None:
                self.probe_turned += wrap(course - self.probe_course)
                self.probe_course = course
            if fc_yaw is not None and self.probe_gyro is not None:
                self.gyro_turned += wrap(fc_yaw - self.probe_gyro)
            self.probe_gyro = fc_yaw
            if abs(self.probe_turned) >= PROBE_TURN:
                self._finish_probe(now)
            elif now - self.state_since > PROBE_TIMEOUT:
                raise SystemExit(
                    "\nThe yaw stick does not turn the vehicle. Are the yaw "
                    "gains zero (bench profile)? Load "
                    "motorblimp-sixmotor-installed.parm.")
            return self.thrust(args.speed), args.probe_yaw

        # Aim further ahead when moving faster: the track answers slowly.
        lookahead = max(args.lookahead, args.lookahead_time * speed)
        (tx, ty), _ = self.ellipse.carrot(x, y, lookahead)
        distance = max(math.hypot(tx - x, ty - y), 1e-6)
        ahead = ((tx - x) / distance, (ty - y) / distance)

        heading = self.heading(course, fc_yaw)
        if heading is None:
            # No yaw angle from the autopilot: steer on the UWB course alone.
            if course is None:
                return self.thrust(args.speed), 0.0
            self.error = wrap(math.atan2(ahead[1], ahead[0]) - course)
            yaw = clamp(self.yaw_sign * args.yaw_gain * self.error,
                        args.yaw_limit)
            slow = 0.4 + 0.6 * max(0.0, math.cos(self.error))
            return self.thrust(args.speed * slow), yaw

        # An airship slides: thrust acts along the nose, but the velocity
        # follows only slowly.  So work out the push that is wanted (keep the
        # speed towards the aim point, cancel the sideways drift), point the
        # nose along that push, and apply the part of it the nose can deliver.
        side = (-ahead[1], ahead[0])
        along = args.forward + args.speed_gain * (
            args.speed - (vx * ahead[0] + vy * ahead[1]))
        across = -args.slip_gain * (vx * side[0] + vy * side[1])
        # Never ask the nose to turn round to brake; braking is done with
        # reverse thrust instead.
        nose_along = max(along, args.min_along)
        across = clamp(across, args.slip_limit * nose_along)
        want = math.atan2(nose_along * ahead[1] + across * side[1],
                          nose_along * ahead[0] + across * side[0])
        self.error = wrap(want - heading)
        yaw = clamp(self.yaw_sign * args.yaw_gain * self.error, args.yaw_limit)
        push = (along * ahead[0] + across * side[0],
                along * ahead[1] + across * side[1])
        forward = push[0] * math.cos(heading) + push[1] * math.sin(heading)
        return max(-args.brake_limit, min(args.forward_limit, forward)), yaw

    def _finish_probe(self, now: float) -> None:
        args = self.args
        self.yaw_sign = 1.0 if self.probe_turned > 0 else -1.0
        self.frame_sign = self.yaw_sign
        turned = abs(self.probe_turned)
        print(f"\nYaw sign measured: {self.yaw_sign:+.0f} "
              f"(next time pass --yaw-sign {self.yaw_sign:+.0f})")
        if abs(self.gyro_turned) >= math.radians(10.0):
            if self.gyro_turned < 0:
                # The yaw rate loop should make a positive stick a positive
                # yaw rate; if it does not, steer by what was measured.
                self.frame_sign = -self.yaw_sign
                print("WARNING: a positive yaw stick gave a negative yaw "
                      "rate. Check the yaw signs of M5/M6 in the mixer.")
            turned = abs(self.gyro_turned)  # the nose leads the track
        else:
            print("No yaw angle from the autopilot: steering on the UWB "
                  "course alone, which is slower and may weave.")
        # The turn includes the spin-up, so this rate is pessimistic.
        rate = turned / (now - self.state_since) * args.yaw_limit / args.probe_yaw
        radius = args.speed / max(rate, 1e-3)
        tightest = min(self.ellipse.a, self.ellipse.b) ** 2 \
            / max(self.ellipse.a, self.ellipse.b)
        print(f"Turn rate about {math.degrees(rate):.0f} deg/s: turn radius "
              f"{radius:.1f} m at {args.speed:.2f} m/s; the ellipse needs "
              f"{tightest:.1f} m at its ends.")
        if radius > 0.7 * tightest:
            print("WARNING: too fast or too tight to follow. Lower --speed "
                  "or use a rounder, larger ellipse.")
        self._enter("FOLLOW", now)

    def _enter(self, state: str, now: float) -> None:
        self.state = state
        self.state_since = now


class AltitudeHold:
    """Hold the barometric height the vehicle had when control started."""

    METRES_PER_HPA = 8.43  # near sea level; only differences matter here

    def __init__(self, gain: float, damping: float, limit: float) -> None:
        self.gain, self.damping, self.limit = gain, damping, limit
        self.reference = None
        self.height = 0.0
        self.rate = 0.0
        self.last = None

    def step(self, now: float, pressure) -> float:
        if pressure is None:
            return 0.0
        if self.reference is None:
            self.reference = pressure
        raw = (self.reference - pressure) * self.METRES_PER_HPA
        if self.last is not None:
            dt = max(now - self.last, 1e-3)
            alpha = min(1.0, dt / 0.5)  # 0.5 s low-pass on the noisy baro
            filtered = self.height + alpha * (raw - self.height)
            self.rate += min(1.0, dt / 1.0) * ((filtered - self.height) / dt - self.rate)
            self.height = filtered
        self.last = now
        return clamp(-self.gain * self.height - self.damping * self.rate,
                     self.limit)


# ----------------------------------------------------------------------- main

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--uwb", required=True,
                        help="serial port of the LinkTrack node, or 'mavlink' "
                             "to use the simulator's own position")
    parser.add_argument("--uwb-baud", type=int, default=UWB_BAUD)
    parser.add_argument("--uwb-noise", type=float, default=0.0,
                        help="simulator only: metres of random error added to "
                             "every position, to imitate UWB")
    parser.add_argument("--tag-id", type=int, default=None,
                        help="LinkTrack id of the tag on this airship "
                             "(needed when several tags are in the air)")
    parser.add_argument("--list", action="store_true",
                        help="print tag coordinates only; send nothing")
    parser.add_argument("--master", default="udpout:192.168.2.1:14550",
                        help="MAVLink endpoint of the vehicle")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--target-system", type=int, default=0,
                        help="only talk to the vehicle with this MAV_SYSID")

    parser.add_argument("--center", type=float, nargs=2, metavar=("X", "Y"),
                        help="ellipse centre, metres in the LinkTrack frame")
    parser.add_argument("--axes", type=float, nargs=2, metavar=("A", "B"),
                        help="semi-axes along X and Y before rotation, metres")
    parser.add_argument("--angle", type=float, default=0.0,
                        help="rotation of the ellipse, degrees")
    parser.add_argument("--reverse", action="store_true",
                        help="fly round the other way")
    parser.add_argument("--laps", type=float, default=0.0,
                        help="stop after this many laps (0 = until Ctrl+C)")
    parser.add_argument("--fence", type=float, default=3.0,
                        help="stop this many metres outside the ellipse")

    parser.add_argument("--speed", type=float, default=0.3,
                        help="ground speed to hold, m/s")
    parser.add_argument("--forward", type=float, default=0.2,
                        help="forward stick fraction that roughly holds "
                             "that speed")
    parser.add_argument("--speed-gain", type=float, default=1.5,
                        help="extra forward stick fraction per m/s too slow")
    parser.add_argument("--slip-gain", type=float, default=0.6,
                        help="how hard sideways drift is opposed, stick "
                             "fraction per m/s")
    parser.add_argument("--slip-limit", type=float, default=0.6,
                        help="largest sideways part of the wanted push as a "
                             "fraction of the forward part (0.6 = the nose "
                             "leans at most about 30 degrees into the drift)")
    parser.add_argument("--min-along", type=float, default=0.1,
                        help="smallest forward part of the wanted push; keeps "
                             "the nose from turning round to brake")
    parser.add_argument("--forward-limit", type=float, default=1.0,
                        help="largest forward stick fraction")
    parser.add_argument("--brake-limit", type=float, default=0.3,
                        help="largest reverse stick fraction when too fast")
    parser.add_argument("--lookahead", type=float, default=1.0,
                        help="shortest distance ahead on the path to aim at, m")
    parser.add_argument("--lookahead-time", type=float, default=2.5,
                        help="aim this many seconds of travel ahead")
    parser.add_argument("--yaw-gain", type=float, default=0.8,
                        help="yaw stick fraction per radian of course error")
    parser.add_argument("--yaw-limit", type=float, default=0.6,
                        help="largest yaw stick fraction")
    parser.add_argument("--yaw-sign", type=int, choices=(-1, 1), default=None,
                        help="skip the measurement: +1 if a positive yaw stick "
                             "turns the track towards +Y from +X, else -1")
    parser.add_argument("--probe-yaw", type=float, default=0.4,
                        help="yaw stick fraction used to measure the yaw sign")
    parser.add_argument("--min-speed", type=float, default=0.08,
                        help="m/s below which the course is not trusted")
    parser.add_argument("--window", type=float, default=1.5,
                        help="seconds of track used for speed and course")
    parser.add_argument("--no-gyro", action="store_true",
                        help="ignore the autopilot's yaw angle and steer on "
                             "the UWB course alone (slower, may weave)")
    parser.add_argument("--course-blend", type=float, default=0.0,
                        help="seconds over which the UWB course corrects the "
                             "gyro heading; 0 = never (default)")

    parser.add_argument("--with-transmitter", action="store_true",
                        help="a safety pilot keeps roll, up/down, arm and "
                             "emergency stop on the real transmitter")
    parser.add_argument("--hold-altitude", action="store_true",
                        help="hold the starting height with the barometer "
                             "(ignored with --with-transmitter)")
    parser.add_argument("--alt-gain", type=float, default=0.5,
                        help="vertical stick fraction per metre of height error")
    parser.add_argument("--alt-damping", type=float, default=0.8,
                        help="vertical stick fraction per m/s of climb rate")
    parser.add_argument("--alt-limit", type=float, default=0.5)

    parser.add_argument("--arm", action="store_true",
                        help="arm the vehicle from this script")
    parser.add_argument("--force", action="store_true",
                        help="with --arm: skip calibration pre-arm checks")
    parser.add_argument("--yes", action="store_true",
                        help="skip the confirmation question")
    parser.add_argument("--log", default=None,
                        help="CSV log file (default: ellipse_<time>.csv)")
    args = parser.parse_args()
    if not args.list:
        if args.center is None or args.axes is None:
            parser.error("--center and --axes are required to fly")
        if min(args.axes) <= 0:
            parser.error("--axes must be positive")
        if not 0.0 <= args.forward <= 1.0:
            parser.error("--forward must be in 0..1")
        if not args.min_speed < args.speed:
            parser.error("--speed must be above --min-speed")
    return args


def list_tags(source) -> int:
    print("Reading the LinkTrack node; Ctrl+C to stop.")
    seen = {}
    last_print = 0.0
    try:
        while True:
            for tag, position in source.poll(None):
                seen[tag] = position
            now = time.monotonic()
            if now - last_print >= 0.5:
                last_print = now
                tags = "   ".join(
                    f"tag {tag}: x={p[0]:+7.2f} y={p[1]:+7.2f} z={p[2]:+6.2f}"
                    for tag, p in sorted(seen.items()))
                print(f"\r{tags or source.describe()}      ", end="", flush=True)
            time.sleep(0.01)
    except KeyboardInterrupt:
        print(f"\nFrames: {source.describe()}")
        if not seen:
            print("No tag coordinates were decoded. Check the port, the baud "
                  "rate (--uwb-baud) and that NAssistant is closed.")
    return 0


def fly(args, source, mav_source) -> int:
    ellipse = Ellipse(args.center[0], args.center[1], args.axes[0],
                      args.axes[1], args.angle, args.reverse)
    fence_radius = max(args.axes) + args.fence
    vehicle = Vehicle(args.master, args.baud, args.target_system)
    track = Track(args.window)
    pilot = Pilot(args, ellipse)
    altitude = AltitudeHold(args.alt_gain, args.alt_damping, args.alt_limit) \
        if args.hold_altitude and not args.with_transmitter else None

    print(f"Waiting for the vehicle on {args.master} and for a UWB fix ...")
    tag_id = args.tag_id
    tags_seen = set()

    def read_uwb() -> None:
        nonlocal tag_id
        for tag, position in source.poll(vehicle):
            tags_seen.add(tag)
            if tag_id is None:
                tag_id = tag
            if tag == tag_id:
                track.add(time.monotonic(), position[0], position[1])

    deadline = time.monotonic() + 30.0
    while not (vehicle.target_system and track.estimate()):
        vehicle.poll(mav_source)
        read_uwb()
        if time.monotonic() > deadline:
            print("Vehicle: " + ("found" if vehicle.target_system else
                                 "NO HEARTBEAT (check the link and SERIAL4_BAUD)"))
            print("UWB: " + ("fix" if track.estimate() else
                             f"NO FIX ({source.describe()})"))
            return 1
        time.sleep(0.01)
    if args.tag_id is None and len(tags_seen) > 1:
        print(f"Several tags are visible: {sorted(tags_seen)}. "
              "Choose this airship's tag with --tag-id.")
        return 1
    x, y, _, _ = track.estimate()
    print(f"Vehicle {vehicle.target_system} connected. Tag {tag_id} at "
          f"x={x:.2f} y={y:.2f}, {ellipse.off_track(x, y):.2f} m from the path.")
    if math.hypot(x - ellipse.cx, y - ellipse.cy) > fence_radius:
        print("The airship is outside the fence already: check --center, "
              "--axes and --fence.")
        return 1

    if not args.yes:
        answer = input("The airship will start moving on its own. Area clear? "
                       "Type yes: ")
        if answer.strip().lower() != "yes":
            print("Cancelled.")
            return 1

    log_name = args.log or time.strftime("ellipse_%Y%m%d_%H%M%S.csv")
    log_file = open(log_name, "w", newline="")
    log = csv.writer(log_file)
    log.writerow(["t", "state", "x", "y", "vx", "vy", "error_deg",
                  "forward", "yaw", "vertical", "laps", "armed"])
    print(f"Logging to {log_name}")

    we_armed = False
    started = time.monotonic()
    next_tick = started
    next_status = started
    next_arm = started + 1.5  # let the centred sticks arrive first
    arm_attempts = 0
    reason = "stopped"
    try:
        while True:
            vehicle.poll(mav_source)
            read_uwb()
            now = time.monotonic()
            if now < next_tick:
                time.sleep(0.002)
                continue
            next_tick = now + TICK

            estimate = track.estimate()
            forward = yaw = vertical = 0.0
            if not vehicle.alive():
                status = "NO VEHICLE LINK"
            elif track.age(now) > UWB_STALE or estimate is None:
                status = "NO UWB FIX"
            elif math.hypot(estimate[0] - ellipse.cx,
                            estimate[1] - ellipse.cy) > fence_radius:
                reason = "left the fence"
                break
            elif not vehicle.armed:
                status = "waiting for arming"
                if args.arm and now >= next_arm:
                    if arm_attempts >= 5:
                        reason = "the flight controller refused to arm"
                        break
                    arm_attempts += 1
                    we_armed = True
                    vehicle.arm(True, args.force)
                    next_arm = now + 4.0
            else:
                forward, yaw = pilot.step(
                    now, estimate, None if args.no_gyro else vehicle.yaw)
                if altitude is not None:
                    vertical = altitude.step(now, vehicle.pressure)
                status = pilot.state
                if args.laps and pilot.laps() >= args.laps:
                    reason = f"{args.laps:g} laps done"
                    break

            if vehicle.target_system:
                vehicle.send_sticks(forward, yaw, vertical, args.with_transmitter)
            if estimate is not None:
                log.writerow([f"{now - started:.2f}", status,
                              *(f"{value:.3f}" for value in estimate),
                              f"{math.degrees(pilot.error):.1f}",
                              f"{forward:.3f}", f"{yaw:.3f}", f"{vertical:.3f}",
                              f"{pilot.laps():.3f}", int(vehicle.armed)])
            if now >= next_status and estimate is not None:
                next_status = now + 0.5
                print(f"\r{status:18s} x={estimate[0]:+6.2f} y={estimate[1]:+6.2f} "
                      f"v={math.hypot(estimate[2], estimate[3]):4.2f} m/s "
                      f"off={ellipse.off_track(estimate[0], estimate[1]):4.2f} m "
                      f"err={math.degrees(pilot.error):+5.0f} deg "
                      f"fwd={forward:+.2f} yaw={yaw:+.2f} "
                      f"laps={pilot.laps():.2f}   ", end="", flush=True)
    except KeyboardInterrupt:
        reason = "interrupted"
    finally:
        print(f"\nStopping: {reason}.")
        if vehicle.target_system:
            for _ in range(10):
                vehicle.send_sticks(0.0, 0.0, 0.0, args.with_transmitter)
                if we_armed:
                    vehicle.arm(False)
                time.sleep(TICK)
            vehicle.release()
        log_file.close()
        print("Sticks neutral" + (", disarmed" if we_armed else "")
              + ", controls released.")
    return 0


def main() -> int:
    args = parse_args()
    if args.uwb == "mavlink":
        if args.list:
            print("--list needs a LinkTrack serial port.")
            return 2
        mav_source = MavlinkSource(args.uwb_noise)
        return fly(args, mav_source, mav_source)
    source = LinkTrackSource(args.uwb, args.uwb_baud)
    if args.list:
        return list_tags(source)
    return fly(args, source, None)


if __name__ == "__main__":
    sys.exit(main())
