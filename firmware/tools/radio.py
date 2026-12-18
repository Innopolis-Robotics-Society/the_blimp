#!/usr/bin/env python3
"""Интерфейс к пульту RadioMaster (CLI прошивки по USB-serial).

Пульт (TX12) по USB отдаёт CLI: ls / read / readsd / set / serialpassthrough /
reboot / play / beep. Этот инструмент — удобная обёртка над ним.

Команды:
  attach                     переподключить USB к WSL (usbipd; после каждого ребута!)
  run <cli-команда...>       выполнить CLI-команду, показать очищенный вывод
  shell                      интерактивная оболочка CLI (стрелки/история, Ctrl+D — выход)
  ls [каталог]               список файлов SD-карты
  reboot [wdt]               перезагрузка пульта
  sniff [--s N]              пассивный слушатель порта (сырые байты)
  raw                        сырой мост терминал <-> порт (для serialpassthrough)

Примеры:
  python3 tools/radio.py run ls /
  python3 tools/radio.py run read /MODELS/model00.yml 8192
  python3 tools/radio.py shell

Порт определяется автоматически (описание USB с "Radio/TX12"); переопределение:
  python3 tools/radio.py --port /dev/ttyACM0 run ls /
"""

import argparse
import os
import re
import subprocess
import sys
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("Нужен pyserial: pip install pyserial")

BAUD = 115200
PROMPT = "> "
ANSI_RE = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")


def find_radio_port():
    ports = list(list_ports.comports())
    for p in ports:
        desc = (p.description or "").lower()
        if any(k in desc for k in ("radio", "tx12", "edgetx", "ersky")):
            return p.device
    for p in ports:
        desc = (p.description or "").lower()
        if p.device.startswith(("/dev/ttyACM", "/dev/ttyUSB")) and "betaflight" not in desc:
            return p.device
    return None


class Radio:
    """Клиент CLI пульта."""

    def __init__(self, port=None, baud=BAUD):
        self.port = port or find_radio_port()
        if not self.port:
            sys.exit("Пульт не найден. Подключить: python3 tools/radio.py attach")
        self.baud = baud
        self.ser = None

    def open(self):
        self.ser = serial.Serial(self.port, self.baud, timeout=0.15)
        # при подключении CLI может рисовать ANSI-заголовок — доглатываем
        time.sleep(0.3)
        self.ser.read(4096)
        return self

    def close(self):
        if self.ser:
            self.ser.close()
            self.ser = None

    def __enter__(self):
        return self.open()

    def __exit__(self, *exc):
        self.close()

    def read_until_prompt(self, timeout=2.0):
        """Читает до приглашения '> ' (или до таймаута)."""
        end, buf = time.time() + timeout, b""
        while time.time() < end:
            try:
                data = self.ser.read(256)
            except serial.SerialException as e:
                raise RuntimeError(f"USB отвалился: {e}") from e
            if data:
                buf += data
                if buf.rstrip().endswith(PROMPT.encode()):
                    break
        return buf

    def cmd(self, line, timeout=2.0):
        """Выполнить CLI-команду, вернуть очищенный вывод."""
        self.ser.reset_input_buffer()
        self.ser.write(line.encode() + b"\r\n")
        raw = self.read_until_prompt(timeout)
        return self._clean(raw, line)

    @staticmethod
    def _clean(raw, sent_line):
        text = ANSI_RE.sub(b"", raw).decode(errors="replace")
        lines = text.replace("\r\n", "\n").split("\n")
        # убираем эхо команды и хвостовое приглашение
        cleaned = [ln for ln in lines if ln.strip() not in (sent_line.strip(), PROMPT.strip())]
        while cleaned and cleaned[-1].strip() == PROMPT.strip():
            cleaned.pop()
        return "\n".join(cleaned).strip()


def cmd_attach(args):
    busid = args.busid or os.environ.get("RADIO_BUSID", "1-7")
    print(f"attach busid={busid}")
    r = subprocess.run(["usbipd.exe", "attach", "--wsl", "--busid", busid],
                       capture_output=True, text=True, timeout=30)
    print((r.stdout + r.stderr).strip().splitlines()[-1] if (r.stdout + r.stderr).strip() else "ok")
    time.sleep(2)
    port = find_radio_port()
    print("пульт:", port or "НЕ НАЙДЕН")
    return 0 if port else 1


def cmd_run(args):
    line = " ".join(args.words)
    with Radio(args.port) as radio:
        print(radio.cmd(line, timeout=args.timeout))
    return 0


def cmd_ls(args):
    with Radio(args.port) as radio:
        print(radio.cmd(f"ls {args.dir}".strip()))
    return 0


def cmd_reboot(args):
    with Radio(args.port) as radio:
        radio.cmd(f"reboot {args.mode}".strip(), timeout=1.0)
    print("перезагрузка отправлена; после ребута: python3 tools/radio.py attach")
    return 0


def cmd_sniff(args):
    with Radio(args.port) as radio:
        print(f"слушаю {radio.port} {args.seconds}с...")
        end, total = time.time() + args.seconds, b""
        while time.time() < end:
            try:
                total += radio.ser.read(256)
            except serial.SerialException as e:
                print("USB отвалился:", e)
                break
        print(f"байт: {len(total)}")
        if total:
            print("hex:", total[:64].hex())
    return 0


def cmd_raw(args):
    """Сырой мост: stdin -> порт, порт -> stdout. Выход: Ctrl+D / Ctrl+C."""
    with Radio(args.port) as radio:
        print(f"сырой мост с {radio.port}, Ctrl+D — выход")

        def pump():
            try:
                while True:
                    data = radio.ser.read(256)
                    if data:
                        sys.stdout.buffer.write(data)
                        sys.stdout.buffer.flush()
            except (serial.SerialException, RuntimeError):
                pass

        t = threading.Thread(target=pump, daemon=True)
        t.start()
        try:
            for line in sys.stdin.buffer:
                radio.ser.write(line)
        except KeyboardInterrupt:
            pass
    return 0


def cmd_shell(args):
    import readline  # noqa: F401  (стрелки/история в input())

    with Radio(args.port) as radio:
        print(f"CLI пульта ({radio.port}), Ctrl+D — выход")
        while True:
            try:
                line = input("radio> ")
            except EOFError:
                print()
                break
            except KeyboardInterrupt:
                print()
                continue
            if not line.strip():
                continue
            try:
                out = radio.cmd(line, timeout=args.timeout)
            except RuntimeError as e:
                print(e)
                print("переподключить: python3 tools/radio.py attach")
                break
            if out:
                print(out)
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="serial-порт пульта (по умолчанию — ищется сам)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("attach", help="переподключить USB к WSL (usbipd)")
    p.add_argument("--busid", default=None, help="usbipd busid (дефолт: 1-7 или $RADIO_BUSID)")

    p = sub.add_parser("run", help="выполнить CLI-команду")
    p.add_argument("words", nargs="+", help="CLI-команда, напр.: ls /")
    p.add_argument("--timeout", type=float, default=3.0)

    p = sub.add_parser("shell", help="интерактивная оболочка CLI")
    p.add_argument("--timeout", type=float, default=3.0)

    p = sub.add_parser("ls", help="список файлов SD")
    p.add_argument("dir", nargs="?", default="/")

    p = sub.add_parser("reboot", help="перезагрузка пульта")
    p.add_argument("mode", nargs="?", default="")

    p = sub.add_parser("sniff", help="пассивный слушатель порта")
    p.add_argument("--s", dest="seconds", type=float, default=5.0)

    sub.add_parser("raw", help="сырой мост терминал <-> порт")

    args = ap.parse_args()
    handlers = {"attach": cmd_attach, "run": cmd_run, "shell": cmd_shell,
                "ls": cmd_ls, "reboot": cmd_reboot, "sniff": cmd_sniff, "raw": cmd_raw}
    return handlers[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
