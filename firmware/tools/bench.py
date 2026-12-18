#!/usr/bin/env python3
"""Bench-обвязка: работа с реальным железом из шелла.

Команды:
  ports                 — список serial-портов, видимых WSL
  identify [port]       — что прошито на плате: DFU / Betaflight / MAVLink / тишина
  listen [port] [--s N] — слушать порт: сырые байты, MAVLink-кадры, CRSF-кадры
  rc [port]             — показывать RC-каналы (CRSF/RC_CHANNELS), Ctrl+C — выход

Примеры:
  python3 tools/bench.py identify
  python3 tools/bench.py listen /dev/ttyACM0 --s 5
"""

import argparse
import subprocess
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("Нужен pyserial: pip install pyserial")

MAV_STX = (0xFE, 0xFD)  # MAVLink v1 / v2
CRSF_SYNC = 0xC8


def is_real_port(p):
    # WSL рисует /dev/ttyS* как заглушки COM-портов Windows (hwid n/a) — пропускаем.
    return p.hwid not in (None, "n/a") or p.device.startswith(("/dev/ttyACM", "/dev/ttyUSB"))


def cmd_ports(_args):
    ports = list(list_ports.comports())
    real = [p for p in ports if is_real_port(p)]
    if not real:
        print("Реальные serial-порты не найдены" + (f" (есть {len(ports)} виртуальных ttyS*)." if ports else "."))
        print("Плата подключена к Windows? Подключите к WSL: см. tools/README.md (usbipd).")
        return 1
    for p in real:
        print(f"{p.device:20} {p.description}  (hwid: {p.hwid})")
    return 0


def sniff(port, seconds, baud):
    """Слушает порт и классифицирует трафик."""
    stats = {"bytes": 0, "mav_v1": 0, "mav_v2": 0, "crsf": 0}
    ascii_sample = b""
    with serial.Serial(port, baud, timeout=0.1) as s:
        s.reset_input_buffer()
        end = time.time() + seconds
        while time.time() < end:
            data = s.read(256)
            if not data:
                continue
            stats["bytes"] += len(data)
            if len(ascii_sample) < 200:
                ascii_sample += data
            for i, b in enumerate(data):
                if b == 0xFE:
                    stats["mav_v1"] += 1
                elif b == 0xFD:
                    stats["mav_v2"] += 1
                elif b == CRSF_SYNC and i + 1 < len(data):
                    stats["crsf"] += 1
    return stats, ascii_sample


def probe_betaflight(port):
    """CLI-проба Betaflight: '#' должен вернуть приглашение '#'."""
    try:
        with serial.Serial(port, 115200, timeout=0.5) as s:
            s.reset_input_buffer()
            s.write(b"\r\n")
            time.sleep(0.2)
            s.write(b"#\r\n")
            time.sleep(0.5)
            return s.read(4096)
    except serial.SerialException as e:
        return f"<ошибка порта: {e}>".encode()


def dfu_present():
    try:
        out = subprocess.run(["dfu-util", "-l"], capture_output=True, text=True, timeout=10)
        return "Found DFU" in out.stdout or "[0a]" in out.stdout
    except FileNotFoundError:
        print("[!] dfu-util не установлен — DFU-устройства не проверяем (sudo apt install dfu-util)")
        return False
    except subprocess.TimeoutExpired:
        return False


def classify(stats, cli_response):
    if isinstance(cli_response, bytes) and (b"#" in cli_response or b"CLI" in cli_response or b"betaflight" in cli_response.lower()):
        return "Betaflight (CLI отвечает)"
    if stats["mav_v1"] or stats["mav_v2"]:
        return "MAVLink-прошивка (кадры в эфире)"
    if stats["crsf"]:
        return "CRSF-трафик (приёмник/телеметрия)"
    if stats["bytes"]:
        return "Непонятный трафик (см. listen)"
    return "Тишина: не прошита / не та скорость / не тот UART"


def cmd_identify(args):
    if dfu_present():
        print("Найдено DFU-устройство (STM32 bootloader) — можно заливать: tools/flash.sh")
    ports = [args.port] if args.port else [p.device for p in list_ports.comports() if is_real_port(p)]
    if not ports:
        print("Serial-порты не найдены.")
        print("Если плата втыкана в Windows — подключите к WSL (tools/README.md, usbipd).")
        return 1
    for p in ports:
        print(f"--- {p} ---")
        try:
            stats, _ = sniff(p, 2.0, 115200)
        except serial.SerialException as e:
            print(f"  не удалось открыть порт: {e}")
            continue
        cli = probe_betaflight(p)
        verdict = classify(stats, cli)
        print(f"  байт за 2с: {stats['bytes']}  (MAV1={stats['mav_v1']}, MAV2={stats['mav_v2']}, CRSF={stats['crsf']})")
        print(f"  вердикт: {verdict}")
    return 0


def cmd_listen(args):
    baud = args.baud
    stats, sample = sniff(args.port or first_port(), args.seconds, baud)
    print(f"байт за {args.seconds}с: {stats}")
    text = sample.decode("ascii", errors="replace")
    print(f"сэмпл (ascii): {text!r}")
    return 0


def first_port():
    ports = [p.device for p in list_ports.comports() if is_real_port(p)]
    if not ports:
        sys.exit("Нет real serial-портов (см. tools/README.md).")
    return ports[0]


def cmd_rx_sniff(args):
    """Слушает UART приёмника через serialpassthrough Betaflight.
    Тишина -> проблема не в софте (линк/пайка/питание). После — перезагрузка платы."""
    port = args.port or first_port()
    with serial.Serial(port, 115200, timeout=0.2) as s:
        s.write(b"\r\n")
        time.sleep(0.2)
        s.write(b"#\r\n")
        time.sleep(0.5)
        s.read(4096)
        s.write(b"serialpassthrough 0 115200\r\n")  # UART1 -> USB
        print(f"passthrough UART1 включён, слушаю {args.seconds}с...")
        time.sleep(0.5)
        s.read(4096)
        total = crsf = 0
        end = time.time() + args.seconds
        while time.time() < end:
            try:
                data = s.read(256)
            except serial.SerialException as e:
                print(f"USB отвалился: {e}")
                break
            total += len(data)
            crsf += sum(1 for b in data if b == CRSF_SYNC)
    print(f"байт: {total}, CRSF-sync (0xC8): {crsf}")
    if total == 0:
        print("Тишина на UART RX: проблема НЕ в софте. Проверить: линк/биндинг, пайку TX->RX, питание приёмника.")
    elif crsf:
        print("Похоже на CRSF-трафик — приёмник жив.")
    else:
        print("Байты есть, но не CRSF — смотреть listen.")
    print("Плата осталась в passthrough — перезагрузить (переткнуть USB).")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ports", help="список serial-портов")

    p = sub.add_parser("identify", help="что прошито на плате")
    p.add_argument("port", nargs="?", default=None)

    p = sub.add_parser("listen", help="слушать порт")
    p.add_argument("port", nargs="?", default=None)
    p.add_argument("--s", dest="seconds", type=float, default=5.0, help="секунд")

    p = sub.add_parser("rc", help="показывать RC-каналы (TODO)")
    p.add_argument("port", nargs="?", default=None)
    p.add_argument("--baud", type=int, default=115200)

    p = sub.add_parser("rx-sniff", help="сырой UART приёмника (Betaflight serialpassthrough)")
    p.add_argument("port", nargs="?", default=None)
    p.add_argument("--s", dest="seconds", type=float, default=8.0, help="секунд")

    args = ap.parse_args()
    if args.cmd == "ports":
        return cmd_ports(args)
    if args.cmd == "identify":
        return cmd_identify(args)
    if args.cmd == "listen":
        return cmd_listen(args)
    if args.cmd == "rc":
        print("TODO: будет после реализации CRSF-парсера в прошивке (RC_CHANNELS по MAVLink).")
        return 0
    if args.cmd == "rx-sniff":
        return cmd_rx_sniff(args)
    return 1


if __name__ == "__main__":
    sys.exit(main())
