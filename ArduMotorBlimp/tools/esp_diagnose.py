#!/usr/bin/env python3
"""Find out where the laptop -> Wi-Fi -> ESP32 (DroneBridge) -> flight
controller link breaks, and write the findings to a report file.

Run it while the laptop is on the ESP32's network:

    esp_diagnose.py                 # ESP32 access point, 192.168.2.1
    esp_diagnose.py 172.20.10.5     # ESP32 as a client of another network

It reads the bridge's own settings and counters over HTTP, listens to what
arrives over UDP for a few seconds and asks the flight controller for one
parameter.  Nothing is changed on the ESP32 or the vehicle.
"""

from __future__ import annotations

import json
import os
import sys
import time
import urllib.request
from collections import Counter
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

mavlink = mavutil.mavlink
LISTEN_SECONDS = 6.0
UDP_PORT = 14550  # DroneBridge default
REPORT = Path.home() / "esp_report.txt"
lines = []


def say(text: str = "") -> None:
    print(text)
    lines.append(text)


def fetch(address: str, page: str):
    try:
        with urllib.request.urlopen(f"http://{address}/{page}", timeout=4) as reply:
            return json.loads(reply.read().decode(errors="replace"))
    except Exception as error:  # timeouts, refused connections, bad JSON
        return f"no answer ({error})"


def serial_bytes(stats) -> int | None:
    """Bytes the bridge has read from its UART, if it reports them."""
    if not isinstance(stats, dict):
        return None
    for key in ("read_bytes", "serial_read_bytes", "uart_read_bytes"):
        if isinstance(stats.get(key), (int, float)):
            return int(stats[key])
    return None


def main() -> int:
    address = sys.argv[1] if len(sys.argv) > 1 else "192.168.2.1"
    say(f"ESP32 bridge diagnosis, {time.strftime('%Y-%m-%d %H:%M:%S')}, "
        f"address {address}")

    say("\n[1] The bridge's own pages")
    pages = {}
    for page in ("api/system/info", "api/settings", "api/system/stats"):
        pages[page] = fetch(address, page)
        say(f"  {page}: {json.dumps(pages[page], ensure_ascii=False)}")
    web_ok = any(isinstance(value, dict) for value in pages.values())
    bytes_before = serial_bytes(pages["api/system/stats"])

    say(f"\n[2] Listening on UDP {address}:{UDP_PORT} for {LISTEN_SECONDS:.0f} s")
    link = mavutil.mavlink_connection(
        f"udpout:{address}:{UDP_PORT}", source_system=255,
        source_component=mavlink.MAV_COMP_ID_MISSIONPLANNER)
    senders: Counter = Counter()
    heartbeats = {}
    vehicle = None
    answered = False
    asked_at = 0.0
    deadline = time.monotonic() + LISTEN_SECONDS
    next_heartbeat = 0.0
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_heartbeat:
            # The bridge only starts forwarding once we have sent to it.
            link.mav.heartbeat_send(mavlink.MAV_TYPE_GCS,
                                    mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            next_heartbeat = now + 1.0
        if vehicle and not answered and now - asked_at > 1.0:
            # Ask for one parameter: an answer proves the way back as well.
            link.mav.param_request_read_send(vehicle, mavlink.MAV_COMP_ID_AUTOPILOT1,
                                             b"SERIAL4_BAUD", -1)
            asked_at = now
        message = link.recv_match(blocking=True, timeout=0.2)
        if message is None or message.get_type() == "BAD_DATA":
            continue
        source = (message.get_srcSystem(), message.get_srcComponent())
        senders[source] += 1
        if message.get_type() == "HEARTBEAT":
            heartbeats[source] = (message.type, message.autopilot)
            if source[1] == mavlink.MAV_COMP_ID_AUTOPILOT1 and \
                    message.type != mavlink.MAV_TYPE_GCS:
                vehicle = source[0]
        elif message.get_type() == "PARAM_VALUE" and \
                message.param_id == "SERIAL4_BAUD":
            answered = True
            say(f"  flight controller answered: SERIAL4_BAUD = "
                f"{message.param_value:g}")
    for source, count in sorted(senders.items()):
        kind = heartbeats.get(source)
        say(f"  system {source[0]} component {source[1]}: {count} messages"
            + (f", heartbeat type {kind[0]} autopilot {kind[1]}" if kind else ""))
    if not senders:
        say("  nothing arrived")

    stats_after = fetch(address, "api/system/stats")
    bytes_after = serial_bytes(stats_after)
    say(f"\n[3] Bridge counters afterwards: "
        f"{json.dumps(stats_after, ensure_ascii=False)}")

    say("\n[4] Verdict")
    settings = pages["api/settings"] if isinstance(pages["api/settings"], dict) else {}
    if settings:
        say("  bridge settings: " + ", ".join(
            f"{key}={settings[key]}" for key in settings
            if any(word in key.lower() for word in ("pin", "baud", "proto", "mode"))))
    if not web_ok and not senders:
        say("  The ESP32 does not answer at all: this computer is not on its "
            "network, or the address is wrong.")
    elif vehicle and answered:
        say("  BOTH DIRECTIONS WORK: the flight controller is heard and it "
            "answers requests.")
    elif vehicle:
        say("  The flight controller is heard, but it did not answer a "
            "request: the line ESP32 TX -> flight controller RX4 is not "
            "working (wire, pad, or the TX pin number on the ESP32 page).")
    else:
        bridge_only = any(source[1] != mavlink.MAV_COMP_ID_AUTOPILOT1
                          for source in senders)
        say("  No flight controller heartbeat comes through the bridge"
            + (" (only the bridge itself is talking)." if bridge_only else "."))
        if bytes_before is not None and bytes_after is not None:
            grown = bytes_after - bytes_before
            if grown > 0:
                say(f"  The ESP32 did read {grown} bytes from its UART in that "
                    "time, so the wire carries data but it is not valid "
                    "MAVLink: the baud rates differ (ESP32 must be 115200) or "
                    "the protocol on the ESP32 page is not MAVLink.")
            else:
                say("  The ESP32 read 0 bytes from its UART: nothing reaches "
                    "its RX pin. TX and RX are swapped, the RX pin number on "
                    "the ESP32 page is wrong, or the wire is not on pad TX4.")
        else:
            say("  The bridge did not report its UART byte counter; see the "
                "raw pages above.")

    REPORT.write_text("\n".join(lines) + "\n")
    print(f"\nReport saved to {REPORT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
