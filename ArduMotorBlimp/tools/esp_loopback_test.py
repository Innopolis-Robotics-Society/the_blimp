#!/usr/bin/env python3
"""Check the laptop -> Wi-Fi -> ESP32 (DroneBridge) -> UART path without a
flight controller.

Bridge the ESP32's two UART GPIOs (the ones entered as UART TX and UART RX in
the DroneBridge web page) with a jumper wire, then run:

    esp_loopback_test.py 172.20.10.5

Every MAVLink heartbeat sent to the ESP32 leaves on its UART TX pin, comes
back on RX through the jumper and is returned over Wi-Fi.
"""

import sys
import time

from pymavlink import mavutil

TEST_SYSID = 254  # distinctive, so an echo cannot be mistaken for a vehicle


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    address = f"udpout:{sys.argv[1]}:14550"
    link = mavutil.mavlink_connection(address, source_system=TEST_SYSID)
    print(f"Sending heartbeats to {address} for 10 s ...")

    sent = echoed = other = 0
    deadline = time.monotonic() + 10.0
    next_send = 0.0
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_send:
            link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                    mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            sent += 1
            next_send = now + 0.5
        message = link.recv_match(blocking=True, timeout=0.1)
        if message is None:
            continue
        if message.get_srcSystem() == TEST_SYSID:
            echoed += 1
        else:
            other += 1

    print(f"sent {sent}, echoed back {echoed}, from other devices {other}")
    if echoed:
        print("OK: Wi-Fi -> ESP32 -> UART -> ESP32 -> Wi-Fi works.")
        return 0
    if other:
        print("The ESP32 answers, but nothing came back through the jumper: "
              "check that the jumper sits on the configured UART TX/RX GPIOs.")
        return 1
    print("Nothing came back. Check: the IP address, that the laptop and the "
          "ESP32 are on the same network, the jumper on the UART GPIOs, and "
          "that the ESP32 protocol is MAVLink.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
