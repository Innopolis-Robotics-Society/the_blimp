"""Запуск FC-конфигуратора: python3 -m fcweb [опции] (из каталога tools/).

Опции:
  --host H --port P        адрес HTTP-сервера (по умолчанию 127.0.0.1:8321);
  --transport usb|blimpnet --port-path /dev/ttyACMx
                           автоподключение при старте (иначе — из SPA);
  --motor-test-timeout S   авто-выключение режима теста моторов (по умолч. 30).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

# Плоские импорты модулей fcweb (как в tools/fleet: каталог модуля на sys.path).
sys.path.insert(0, str(Path(__file__).resolve().parent))

from backend import FcBackend  # noqa: E402
from server import run_server  # noqa: E402
import backend as backend_mod  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="fcweb", description="Web-конфигуратор FC (USB + blimpnet)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8321)
    parser.add_argument("--transport", choices=("usb", "blimpnet"),
                        help="автоподключение: транспорт")
    parser.add_argument("--port-path",
                        help="автоподключение: serial-порт "
                             "(FC: /dev/ttyACM1, шлюз esp1: /dev/ttyACM0)")
    parser.add_argument("--motor-test-timeout", type=float, default=30.0,
                        help="таймаут авто-выключения теста моторов, с")
    args = parser.parse_args(argv)

    if bool(args.transport) != bool(args.port_path):
        parser.error("--transport и --port-path задаются вместе")

    backend_mod.MOTOR_TEST_TIMEOUT_S = args.motor_test_timeout
    backend = FcBackend()
    if args.transport:
        status = backend.connect(args.transport, args.port_path)
        print(f"fcweb: подключено {args.transport} ({args.port_path}), "
              f"пакетов/с: {status['packets_per_s']}", flush=True)
    return run_server(args.host, args.port, backend)


if __name__ == "__main__":
    sys.exit(main())
