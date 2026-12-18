#!/usr/bin/env python3
"""Проверка serial-порта в ИЗОЛИРОВАННОМ процессе (защита от «зомби»-портов).

Зомби-порт — устройство, оставшееся после отвала usbipd: open() на нём уводит
процесс в D-state, из которого его не убить. Поэтому открытие порта всегда
делается в отдельном процессе с жёстким таймаутом: если процесс завис —
родитель просто отбрасывает его и рапортует о зомби.

Запуск:  python3 probe_port.py /dev/ttyACM0
         python3 probe_port.py rfc2217://192.168.0.10:4001
Коды:    0 — порт открылся; 2 — ошибка открытия; 3 — зависание (зомби).
Скрипт автономен (без импорта пакета) и импортирует pyserial лениво.
Для serial-over-IP URL (rfc2217://, socket://, tcp://) проверяется только
TCP-соединение с шлюзом (без serial-семантики и без переключения DTR/RTS).
"""

import socket
import sys

NETWORK_SCHEMES = ("rfc2217://", "socket://", "tcp://")


def _probe_url(url):
    rest = url.split("://", 1)[1]
    hostport, _, _path = rest.partition("/")
    host, _, port_s = hostport.rpartition(":")
    if not host or not port_s.isdigit():
        print(f"не разобрал адрес шлюза: {url}", file=sys.stderr)
        return 2
    try:
        with socket.create_connection((host, int(port_s)), timeout=5.0):
            pass
    except OSError as e:
        print(f"{type(e).__name__}: {e}", file=sys.stderr)
        return 2
    return 0


def main(argv):
    if len(argv) != 2:
        print("usage: probe_port.py PORT", file=sys.stderr)
        return 1
    port = argv[1]
    if port.lower().startswith(NETWORK_SCHEMES):
        return _probe_url(port)
    try:
        import serial
    except ImportError:
        print("Нужен pyserial: pip install pyserial", file=sys.stderr)
        return 1
    try:
        # DTR/RTS — оба ПОДНЯТЫ (дефолт pyserial): безопасное состояние для
        # схемы автосброса наших ESP-плат; dtr=False/rts=False ресетит узел.
        ser = serial.Serial()
        ser.port = port
        ser.dtr = True
        ser.rts = True
        ser.timeout = 0.2
        ser.open()
        ser.close()
    except Exception as e:  # noqa: BLE001 — рапортуем любую ошибку открытия
        print(f"{type(e).__name__}: {e}", file=sys.stderr)
        return 2
    print("ok")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
