#!/usr/bin/env python3
"""Консоль ESP-узла blimpnet: команды узла по serial (см. firmware/esp/README.md).

Команды:
  ports                 — список serial-портов, видимых WSL
  cmd <words...>        — одна команда консоли узла, ответ на stdout
  monitor [--s N]       — слушать вывод узла (Ctrl+C — выход)
  smoke <other_id>      — быстрая проверка узла: info → neighbors → ping → pong

Примеры:
  python3 tools/esp_node.py -p /dev/ttyACM0 cmd info
  python3 tools/esp_node.py -p /dev/ttyACM0 smoke 0x0012
"""

import argparse
import os
import sys
import time

# Ядро инструментов — общее с fleet: безопасное открытие портов (safeio) и
# разбор ответа консоли (nodeconsole). Дублировать логику не будем.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "fleet"))

import safeio  # noqa: E402

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("Нужен pyserial: pip install pyserial")

from nodeconsole import CONSOLE_BAUD, PROMPT, read_response  # noqa: E402


def is_real_port(p):
    return p.device and (p.device.startswith("/dev/ttyACM") or
                         p.device.startswith("/dev/ttyUSB"))


def cmd_ports(_args):
    ports = [p for p in list_ports.comports() if is_real_port(p)]
    if not ports:
        print("serial-портов нет (usbipd attach --wsl?)")
        return 1
    for p in ports:
        print(f"{p.device}  {p.description}")
    return 0


def open_port(args):
    # Правило стенда: порт — только через изолированную проверку (safeio);
    # DTR/RTS держим поднятыми — иначе плата ресетится при подключении.
    return safeio.open_checked(args.port, baud=CONSOLE_BAUD)


def drain(ser, seconds=0.3):
    """Сброс накопленного вывода (баннер, HELLO-сообщения)."""
    end = time.time() + seconds
    while time.time() < end:
        ser.read(256)


def send_cmd(ser, command, timeout=2.0):
    """Отправить команду, прочитать ответ до промпта. -> список строк.

    Разбор общий с fleet (nodeconsole.read_response).
    """
    return read_response(ser, command, timeout=timeout)


def cmd_cmd(args):
    with open_port(args) as ser:
        drain(ser)
        for line in send_cmd(ser, " ".join(args.words), timeout=args.timeout):
            print(line)
    return 0


def cmd_monitor(args):
    with open_port(args) as ser:
        end = time.time() + args.seconds if args.seconds else None
        try:
            while end is None or time.time() < end:
                chunk = ser.read(256)
                if chunk:
                    sys.stdout.write(chunk.decode(errors="replace"))
                    sys.stdout.flush()
        except KeyboardInterrupt:
            pass
    return 0


def cmd_smoke(args):
    other = args.other_id
    with open_port(args) as ser:
        drain(ser, 0.5)
        print(f"== info ==")
        for line in send_cmd(ser, "info"):
            print(line)
        print(f"== neighbors ==")
        neighbors = send_cmd(ser, "neighbors")
        for line in neighbors:
            print(line)
        print(f"== ping {other} ==")
        ping_lines = send_cmd(ser, f"ping {other}")
        for line in ping_lines:
            print(line)
        # PONG прилетает за миллисекунды — может успеть в окно ответа ping.
        ok = any(line.startswith("pong") for line in ping_lines)
        if not ok:
            print("== жду pong ==")
            end = time.time() + 5.0
            buf = b""
            while time.time() < end and not ok:
                chunk = ser.read(256)
                if not chunk:
                    continue
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode(errors="replace").strip()
                    if text.startswith("> "):
                        text = text[2:].strip()
                    if not text or text == ">":
                        continue
                    print(text)
                    if text.startswith("pong"):
                        ok = True
                        break
        if ok:
            print("SMOKE OK: узел на связи, PONG получен")
            return 0
        print(f"SMOKE FAIL: PONG от {other} не получен")
        return 1


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", help="serial-порт (напр. /dev/ttyACM0)")
    ap.add_argument("--timeout", type=float, default=2.0,
                    help="таймаут ответа консоли, с")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ports")
    p_cmd = sub.add_parser("cmd")
    p_cmd.add_argument("words", nargs="+", help="команда консоли узла")
    p_mon = sub.add_parser("monitor")
    p_mon.add_argument("--s", dest="seconds", type=float, default=None,
                       help="слушать N секунд (без аргумента — до Ctrl+C)")
    p_smoke = sub.add_parser("smoke")
    p_smoke.add_argument("other_id", help="node id соседа (dec или 0x hex)")

    args = ap.parse_args()
    if args.cmd != "ports" and not args.port:
        ap.error("нужен -p/--port")

    return {"ports": cmd_ports, "cmd": cmd_cmd,
            "monitor": cmd_monitor, "smoke": cmd_smoke}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
