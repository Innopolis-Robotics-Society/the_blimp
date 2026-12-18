#!/usr/bin/env python3
"""Клиент внутреннего ELRS-модуля пульта (CRSF device protocol).

Требуется: настройка пульта USB-VCP = LUA (USB-порт отдан серийному интерфейсу
радиомодуля). Протокол — тот же, что в elrsV3.lua (ExpressLRS):
0x28 ping, 0x29 device info, 0x2C запрос поля, 0x2B данные поля, 0x2D команда.

Команды:
  ping                 поиск устройств (версия/имя/число полей)
  fields [--device ID] дерево параметров модуля (включая команды: Bind и т.п.)
  cmd <имя>            выполнить командное поле по имени (например: bind, wifi)
  bind                 короткий путь: найти поле Bind и выполнить
  bridge               включить мост CLI -> rfmod (serialpassthrough rfmod 0 hangup)
  raw <hex>            отправить сырой кадр (payload типа 0xNN ...)

Флаг --bridge у ping/fields/cmd/bind: включить мост перед работой
(завершится сам при закрытии порта — аргумент hangup).

Примеры:
  python3 tools/elrs_mod.py ping
  python3 tools/elrs_mod.py fields
  python3 tools/elrs_mod.py bind
"""

import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("Нужен pyserial: pip install pyserial")

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from radio import find_radio_port  # noqa: E402

CRSF_SYNC = 0xC8
ADDR_MODULE = 0xEE      # ELRS TX module
ADDR_LUA = 0xEF         # handset id для ELRS-модуля (как в elrsV3.lua)
ADDR_BROADCAST = 0x00
ADDR_RADIO = 0xEA


def engage_bridge(ser, baud=3750000):
    """Включает мост USB -> внутренний радиомодуль (EdgeTX CLI: rfmod 0).

    ВАЖНО: EdgeTX инициализирует UART модуля на боде USB-соединения.
    Внутренний модуль TX12 MK2 работает на **3.75M** (SYS -> Hardware ->
    Internal RF / Baudrate) — после включения моста переключаем бод порта
    (мост отслеживает смену и перенастраивает UART модуля).
    Выход из моста через usbipd невозможен (DTR/break не проходят) —
    требуется физическое переподключение USB-кабеля пульта.
    """
    ser.reset_input_buffer()
    # бод — явным аргументом (надёжнее переключения на лету)
    ser.write(f"serialpassthrough rfmod 0 {baud} hangup\r\n".encode())
    time.sleep(0.6)
    ser.read(4096)  # эхо/баннер
    ser.baudrate = baud
    time.sleep(0.5)
    ser.read(4096)


def crc8_dvb_s2(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def crsf_frame(ftype, payload):
    body = bytes([ftype]) + bytes(payload)
    return bytes([CRSF_SYNC, len(body) + 1]) + body + bytes([crc8_dvb_s2(body)])


class Module:
    def __init__(self, port=None):
        self.port = port or find_radio_port()
        if not self.port:
            sys.exit("Пульт не найден (и USB-VCP = LUA?). См. tools/radio.py attach")
        self.ser = serial.Serial(self.port, 115200, timeout=0.1)

    def close(self):
        if self.ser:
            try:
                # аргумент hangup моста rfmod: завершается по падению DTR
                self.ser.dtr = False
                time.sleep(0.3)
            except Exception:
                pass
            self.ser.close()
            self.ser = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def bridge(self, baud=3750000):
        engage_bridge(self.ser, baud)
        return self

    def send(self, ftype, payload):
        self.ser.write(crsf_frame(ftype, payload))

    def frames(self, duration=1.0):
        """Собирает валидные кадры (type, payload) за duration секунд."""
        end, buf, out = time.time() + duration, b"", []
        while time.time() < end:
            try:
                buf += self.ser.read(256)
            except serial.SerialException as e:
                print("USB отвалился:", e)
                break
            while True:
                i = buf.find(bytes([CRSF_SYNC]))
                if i < 0:
                    buf = b""
                    break
                if len(buf) < i + 2:
                    buf = buf[i:]
                    break
                ln = buf[i + 1]
                if ln < 2 or ln > 64:
                    buf = buf[i + 1:]
                    continue
                if len(buf) < i + 2 + ln:
                    buf = buf[i:]
                    break
                frame = buf[i + 2:i + 2 + ln]
                buf = buf[i + 2 + ln:]
                body, crc = frame[:-1], frame[-1]
                if crc8_dvb_s2(body) == crc:
                    out.append((body[0], body[1:]))
        return out

    def ping(self, duration=1.5):
        self.send(0x28, [ADDR_BROADCAST, ADDR_RADIO])
        devices = []
        for ftype, payload in self.frames(duration):
            if ftype == 0x29 and len(payload) > 2:
                dev = parse_device_info(payload)
                if dev and all(d["id"] != dev["id"] for d in devices):
                    devices.append(dev)
        return devices

    def load_field(self, dev_id, field_id, timeout=1.0):
        """Загружает поле (с учётом чанков). Возвращает dict или None."""
        data, chunk = b"", 0
        for _ in range(16):
            self.send(0x2C, [dev_id, ADDR_LUA, field_id, chunk])
            got = None
            end = time.time() + timeout
            while time.time() < end and got is None:
                for ftype, payload in self.frames(0.25):
                    if ftype == 0x2B and len(payload) >= 4 and payload[1] == dev_id and payload[2] == field_id:
                        got = payload
                        break
            if got is None:
                return None
            data += bytes(got[4:])
            if got[3] == 0:
                return parse_field(field_id, data)
            chunk += 1
        return None


def parse_device_info(payload):
    name_end = payload.find(b"\x00", 2)
    if name_end < 0:
        return None
    name = payload[2:name_end].decode(errors="replace")
    rest = payload[name_end + 1:]
    if len(rest) < 13:
        return None
    return {
        "id": payload[1],
        "name": name,
        "serial": rest[:4],
        "is_elrs": rest[:4] == b"ELRS",
        "fldcnt": rest[12],
    }


FIELD_TYPES = {0: "UINT8", 1: "INT8", 2: "UINT16", 3: "INT16", 4: "UINT32",
               5: "INT32", 6: "FLOAT", 7: "TEXTSEL", 8: "STRING", 9: "FOLDER",
               10: "INFO", 11: "STRING?", 12: "???", 13: "COMMAND",
               14: "EXIT", 15: "DEVICE"}


def parse_field(field_id, data):
    if len(data) < 3:
        return None
    parent = data[0]
    ftype = data[1] & 0x7F
    hidden = bool(data[1] & 0x80)
    name_end = data.find(b"\x00", 2)
    if name_end < 0:
        return None
    name = data[2:name_end].decode(errors="replace")
    extra = {}
    if ftype == 13 and len(data) > name_end + 2:
        info_end = data.find(b"\x00", name_end + 3)
        extra = {
            "status": data[name_end + 1],
            "timeout": data[name_end + 2],
            "info": data[name_end + 3:info_end if info_end > 0 else None].decode(errors="replace"),
        }
    return {"id": field_id, "parent": parent, "type": ftype, "hidden": hidden,
            "name": name, "type_name": FIELD_TYPES.get(ftype, str(ftype)), **extra}


def get_tree(mod, dev_id, fldcnt):
    fields = []
    for fid in range(fldcnt):
        f = mod.load_field(dev_id, fid)
        if f:
            fields.append(f)
        else:
            print(f"  [!] поле {fid} не загрузилось", file=sys.stderr)
    return fields


def cmd_ping(args):
    with Module(args.port) as mod:
        if args.bridge:
            mod.bridge()
        devs = mod.ping()
        if not devs:
            print("Устройства не ответили. Проверь: USB-VCP = LUA, модуль включён.")
            return 1
        for d in devs:
            print(f"id=0x{d['id']:02X}  {d['name']!r}  поля={d['fldcnt']}  "
                  f"serial={d['serial'].hex()}  ELRS={'да' if d['is_elrs'] else 'нет'}")
        return 0


def cmd_fields(args):
    with Module(args.port) as mod:
        if args.bridge:
            mod.bridge()
        dev_id = args.device if args.device is not None else ADDR_MODULE
        fldcnt = args.count
        if fldcnt is None:
            devs = mod.ping()
            if not devs:
                print("Модуль не ответил.")
                return 1
            d = devs[0] if args.device is None else next((x for x in devs if x["id"] == args.device), devs[0])
            dev_id, fldcnt = d["id"], d["fldcnt"]
            print(f"модуль: id=0x{dev_id:02X} {d['name']!r} полей={fldcnt}")
        fields = get_tree(mod, dev_id, fldcnt)
        for f in fields:
            indent = "  " if f["parent"] else ""
            cmd_info = f" status={f.get('status')} info={f.get('info')!r}" if f["type"] == 13 else ""
            print(f"{indent}#{f['id']:<3} [{f['type_name']:<8}] {f['name']}{cmd_info}")
        return 0


def execute_command(mod, dev_id, field, timeout=15.0):
    """Выполняет командное поле: статус 1 (exec) + опрос статуса до 0."""
    print(f"выполняю: {field['name']!r} (#{field['id']}) ...")
    mod.send(0x2D, [dev_id, ADDR_LUA, field["id"], 1])
    end = time.time() + timeout
    while time.time() < end:
        time.sleep(1.0)
        mod.send(0x2D, [dev_id, ADDR_LUA, field["id"], 6])  # lcsQuery
        cur = mod.load_field(dev_id, field["id"], timeout=1.0)
        if cur:
            print(f"  status={cur.get('status')} info={cur.get('info')!r}")
            if cur.get("status") == 0:
                print("выполнено.")
                return True
    print("таймаут ожидания.")
    return False


def find_command(fields, name):
    name_l = name.lower()
    for f in fields:
        if f["type"] == 13 and (f["name"].lower() == name_l or name_l in f["name"].lower()):
            return f
    return None


def cmd_cmd(args):
    with Module(args.port) as mod:
        if args.bridge:
            mod.bridge()
        devs = mod.ping()
        if not devs:
            print("Модуль не ответил.")
            return 1
        d = devs[0]
        fields = get_tree(mod, d["id"], d["fldcnt"])
        f = find_command(fields, args.name)
        if not f:
            print(f"Командное поле {args.name!r} не найдено. Доступные команды:")
            for x in fields:
                if x["type"] == 13:
                    print("  ", x["name"])
            return 1
        return 0 if execute_command(mod, d["id"], f) else 1


def cmd_bind(args):
    args.name = "bind"
    return cmd_cmd(args)


def cmd_bridge(args):
    import subprocess
    with Module(args.port) as mod:
        mod.bridge()
        print("мост rfmod 0 включён (закрытие порта завершает его — hangup)")
        print("дальше: python3 tools/elrs_mod.py ping и др.")
    return 0


def cmd_raw(args):
    data = bytes.fromhex(args.hex.replace(" ", ""))
    with Module(args.port) as mod:
        mod.ser.write(data)
        for ftype, payload in mod.frames(2.0):
            print(f"type=0x{ftype:02X} payload={payload.hex()}")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None)
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ping", help="поиск устройств").add_argument("--bridge", action="store_true")
    p = sub.add_parser("fields", help="дерево параметров")
    p.add_argument("--device", type=lambda x: int(x, 0), default=None)
    p.add_argument("--count", type=int, default=None)
    p.add_argument("--bridge", action="store_true")
    p = sub.add_parser("cmd", help="выполнить командное поле по имени")
    p.add_argument("name")
    p.add_argument("--bridge", action="store_true")
    p = sub.add_parser("bind", help="выполнить поле Bind")
    p.add_argument("--bridge", action="store_true")
    sub.add_parser("bridge", help="включить мост к модулю (rfmod 0)")
    p = sub.add_parser("raw", help="сырой кадр (hex)")
    p.add_argument("hex")

    args = ap.parse_args()
    handlers = {"ping": cmd_ping, "fields": cmd_fields, "cmd": cmd_cmd,
                "bind": cmd_bind, "bridge": cmd_bridge, "raw": cmd_raw}
    return handlers[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
