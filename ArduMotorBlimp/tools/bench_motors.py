#!/usr/bin/env python3
"""Step the motors on the bench without a transmitter or typed commands.

The script checks the parameters that decide whether motors can run, feeds the
flight controller a virtual centred transmitter, arms, then walks one stick
through fixed steps while printing what really leaves the motor outputs.
Watch the motors and note the first step at which they turn.

    bench_motors.py                      # horizontal motors M5/M6 (RC3)
    bench_motors.py --group vertical     # vertical motors M1-M4 (RC2)
    bench_motors.py --force              # skip calibration pre-arm checks

Close MAVProxy first: only one program can hold the serial port.
PROPELLERS OFF.  Ctrl+C stops, disarms and releases the controls.
"""

from __future__ import annotations

import argparse
import sys
import time

from pymavlink import mavutil

NEUTRAL = 1500
FORCE_ARM_MAGIC = 21196  # MAV_CMD_COMPONENT_ARM_DISARM param2: bypass checks
SEND_PERIOD = 0.05

GROUPS = {
    # name: (RC channel index, stick meaning, motor numbers)
    "forward": (2, "RC3 forward/backward", (5, 6)),
    "vertical": (1, "RC2 up/down", (1, 2, 3, 4)),
}
STEPS = (1500, 1600, 1700, 1800, 1900, 1500, 1400, 1300, 1200, 1100, 1500)

# (parameter, expected value, what goes wrong otherwise)
CHECKS = (
    ("SERVO1_TRIM", 1500, "neutral must be 1500"),
    ("SERVO2_TRIM", 1500, "neutral must be 1500"),
    ("SERVO3_TRIM", 1500, "neutral must be 1500"),
    ("SERVO4_TRIM", 1500, "neutral must be 1500"),
)
# Motor5/Motor6 are found through SERVOn_FUNCTION (outputs 5/6, or 7/8 after
# a move to the spare pads); their trims and the DShot masks must follow.
HORIZONTAL_FUNCTIONS = {5: 37, 6: 38}
INFO = ("MAN_FWD_MAX", "MAN_UP_MAX", "MIX_OUT_MAX", "MIX_DEADBAND",
        "ATC_ANG_RLL_P", "ATC_ANG_PIT_P", "ATC_RAT_YAW_P")


class Bench:
    def __init__(self, master: str, baud: int) -> None:
        self.link = mavutil.mavlink_connection(master, baud=baud,
                                               source_system=255)
        self.rc = [NEUTRAL, NEUTRAL, NEUTRAL, NEUTRAL, 65535, 1000, 65535, 65535]
        self.armed = False
        self.servo = None
        self.texts = []
        self.sending = False
        self._next_send = 0.0
        self._next_heartbeat = 0.0

    def connect(self) -> None:
        print("Waiting for the flight controller ...", flush=True)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            self.link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                         mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                                         0, 0, 0)
            message = self.link.recv_match(type="HEARTBEAT", blocking=True,
                                           timeout=1)
            # Only the autopilot itself counts: a telemetry bridge such as the
            # DroneBridge ESP32 sends heartbeats under the same system id.
            if message and message.type != mavutil.mavlink.MAV_TYPE_GCS and \
                    message.get_srcComponent() == \
                    mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1:
                self.link.target_system = message.get_srcSystem()
                self.link.target_component = message.get_srcComponent()
                print(f"Connected to vehicle {self.link.target_system}.")
                return
        raise SystemExit("No heartbeat. Is MAVProxy still open on this port?")

    def request_streams(self) -> None:
        for message_id in (mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,):
            self.link.mav.command_long_send(
                self.link.target_system, self.link.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                message_id, 100000, 0, 0, 0, 0, 0)

    def read_param(self, name: str):
        for _ in range(3):
            self.link.mav.param_request_read_send(
                self.link.target_system, self.link.target_component,
                name.encode(), -1)
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                message = self.link.recv_match(type="PARAM_VALUE",
                                               blocking=True, timeout=0.2)
                if message and message.param_id == name:
                    return message.param_value
        return None

    def pump(self, duration: float) -> None:
        """Keep the link alive for `duration` s: overrides, heartbeat, input."""
        deadline = time.monotonic() + duration
        while True:
            now = time.monotonic()
            if self.sending and now >= self._next_send:
                self.link.mav.rc_channels_override_send(
                    self.link.target_system, self.link.target_component,
                    *self.rc)
                self._next_send = now + SEND_PERIOD
            if now >= self._next_heartbeat:
                self.link.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self._next_heartbeat = now + 1.0
            message = self.link.recv_match(blocking=True, timeout=0.02)
            if message is not None:
                kind = message.get_type()
                if kind == "HEARTBEAT" and \
                        message.type != mavutil.mavlink.MAV_TYPE_GCS and \
                        message.get_srcComponent() == \
                        mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1:
                    self.armed = bool(message.base_mode &
                                      mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                elif kind == "SERVO_OUTPUT_RAW":
                    self.servo = message
                elif kind == "STATUSTEXT":
                    self.texts.append(message.text)
                    print(f"    AP: {message.text}")
            if now >= deadline:
                return

    def arm(self, arm: bool, force: bool = False) -> None:
        self.link.mav.command_long_send(
            self.link.target_system, self.link.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1 if arm else 0, FORCE_ARM_MAGIC if force else 0, 0, 0, 0, 0, 0)

    def outputs(self, motors) -> str:
        if self.servo is None:
            return "no SERVO_OUTPUT_RAW yet"
        return " ".join(f"M{m}={getattr(self.servo, f'servo{m}_raw')}"
                        for m in motors)

    def shutdown(self) -> None:
        # Neutral sticks and a disarm are enough.  The emergency stop is left
        # released: a latched stop would block the next arming attempt from
        # MAVProxy or the transmitter with "Motors Emergency Stopped".
        self.rc[:4] = [NEUTRAL] * 4
        self.rc[5] = 1000
        self.sending = True
        for _ in range(5):
            self.arm(False)
            self.pump(0.1)
        self.sending = False
        self.link.mav.rc_channels_override_send(
            self.link.target_system, self.link.target_component, *([0] * 8))


def check_parameters(bench: Bench) -> bool:
    print("\nParameters that decide whether motors can run:")
    ok = True
    for name, expected, why in CHECKS:
        value = bench.read_param(name)
        if value is None and name.startswith("SERVO_BLH_"):
            # The simulator has no DShot/BLHeli parameters at all.
            print(f"  n/a {name:17s} {'absent':>9s}   (no DShot on this target)")
            continue
        good = value is not None and abs(value - expected) < 0.5
        ok &= good
        shown = "no answer" if value is None else f"{value:g}"
        print(f"  {'ok ' if good else 'BAD'} {name:17s} {shown:>9s}"
              + ("" if good else f"   <- should be {expected}: {why}"))

    outputs = {}
    for output in range(1, 9):
        value = bench.read_param(f"SERVO{output}_FUNCTION")
        for motor, function in HORIZONTAL_FUNCTIONS.items():
            if value is not None and abs(value - function) < 0.5 and \
                    motor not in outputs:
                outputs[motor] = output
    for motor, function in HORIZONTAL_FUNCTIONS.items():
        output = outputs.get(motor)
        if output is None:
            print(f"  BAD {'Motor%d' % motor:17s} {'none':>9s}"
                  f"   <- no SERVOn_FUNCTION is {function}")
            ok = False
            continue
        name = f"SERVO{output}_TRIM"
        value = bench.read_param(name)
        good = value is not None and abs(value - 1500) < 0.5
        ok &= good
        shown = "no answer" if value is None else f"{value:g}"
        print(f"  {'ok ' if good else 'BAD'} {name:17s} {shown:>9s}"
              + ("" if good else
                 f"   <- should be 1500: neutral of Motor{motor} on output {output}"))

    # Both masks equal: 15 (horizontals on PWM) or 15 plus the bits of the
    # outputs carrying the horizontal motors (63 on pads 5/6, 207 on 7/8).
    mask = bench.read_param("SERVO_BLH_MASK")
    mask_3d = bench.read_param("SERVO_BLH_3DMASK")
    if mask is None and mask_3d is None:
        print(f"  n/a {'SERVO_BLH_MASK':17s} {'absent':>9s}   (no DShot on this target)")
    else:
        horizontal_bits = sum(1 << (output - 1) for output in outputs.values())
        value, value_3d = int(mask or 0), int(mask_3d or 0)
        good = value == value_3d and value & 15 == 15 and \
            value & ~(15 | horizontal_bits) == 0
        ok &= good
        print(f"  {'ok ' if good else 'BAD'} {'SERVO_BLH_MASK':17s} {value:>9d}"
              + ("" if good else
                 f"   <- 3D mask is {value_3d}: both must be 15 (horizontals on "
                 f"PWM) or {15 | horizontal_bits} (horizontals on DShot)"))
    print("For information:")
    for name in INFO:
        value = bench.read_param(name)
        print(f"      {name:17s} {'no answer' if value is None else f'{value:g}':>9s}")
    return ok


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--master", default="/dev/cu.usbmodem101")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--group", choices=sorted(GROUPS), default="forward")
    parser.add_argument("--hold", type=float, default=2.5,
                        help="seconds to hold every step")
    parser.add_argument("--force", action="store_true",
                        help="force-arm past calibration pre-arm checks")
    parser.add_argument("--yes", action="store_true",
                        help="skip the propellers-off question")
    args = parser.parse_args()

    channel, stick, motors = GROUPS[args.group]
    bench = Bench(args.master, args.baud)
    bench.connect()
    bench.request_streams()

    if not check_parameters(bench):
        print("\nFix the BAD lines first (param set <name> <value>, then "
              "reboot); the motors cannot behave correctly with them.")
        return 1

    if not args.yes:
        answer = input("\nPropellers OFF and the airship cannot move? "
                       "Type yes to spin motors: ")
        if answer.strip().lower() != "yes":
            print("Cancelled.")
            return 1

    try:
        print("\nFeeding a centred virtual transmitter ...")
        bench.sending = True
        bench.pump(2.0)

        # Right after a boot the attitude estimate needs a few seconds, so a
        # refusal is retried a few times before giving up.
        for attempt in range(1, 6):
            print(f"Arming{' (forced)' if args.force else ''}, "
                  f"attempt {attempt} ...")
            bench.arm(True, args.force)
            deadline = time.monotonic() + 4
            while not bench.armed and time.monotonic() < deadline:
                bench.pump(0.3)
            if bench.armed:
                break
        if not bench.armed:
            print("\nThe flight controller REFUSED to arm; the reasons are the "
                  "'AP: Arm:'/'AP: PreArm:' lines above.\nCalibration "
                  "complaints can be bypassed for a bench test with --force.")
            return 1
        print(f"ARMED. Neutral outputs: {bench.outputs(range(1, 7))}\n")

        print(f"Stepping {stick}; watch motors "
              f"{', '.join('M%d' % m for m in motors)}:")
        for value in STEPS:
            bench.rc[channel] = value
            bench.pump(args.hold)
            note = "stop" if value == NEUTRAL else \
                ("forward/up" if value > NEUTRAL else "reverse/down")
            print(f"  stick {value} ({note:10s}) -> {bench.outputs(motors)}",
                  flush=True)
        print("\nDone. Tell which step first made the motors turn, and in "
              "which direction(s).")
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        bench.shutdown()
        print("Disarmed, controls released.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
