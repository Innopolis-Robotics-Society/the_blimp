"""MAVLink v2: сборка и разбор кадров FC-конфигуратора (только stdlib).

В духе tools/fleet/mavframes.py, но таблица CRC_EXTRA ПОЛНАЯ для сообщений
fcweb (ловушка №7 handoff-uart-fc-esp: неизвестный crc_extra -> кадр уходит с
неверной контрольной суммой и FC его МОЛЧА отбрасывает). Раскладки полей —
порядок НА ПРОВОДЕ (MAVLink сортирует поля по размеру, extension-поля — в
конце; раскладки сверены с pymavlink, см. tests/test_mavcodec.py).

Сборка: struct -> payload, хвостовые нули усекаются (правило MAVLink2) ->
кадр. Разбор: payload дополняется нулями до размера формата (усечённые
хвостовые поля = нули). Парсер — инкрементальный, устойчив к мусору (шлюз
esp1 мешает в поток служебные строки консоли).
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field

MAVLINK_V2_MAGIC = 0xFD
MAVLINK_V1_MAGIC = 0xFE


def x25_crc(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/MCRF4XX (X.25) с накоплением — как mavlink_crc_accumulate."""
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


# Имя -> (msgid, формат struct НА ПРОВОДЕ, имена полей в том же порядке,
# crc_extra). Источник раскладок и crc: pymavlink (common.xml) и
# dialects/blimp.xml (BLIMP_UWB_STATUS).
SPECS: dict[str, tuple[int, str, tuple[str, ...], int]] = {
    "HEARTBEAT": (0, "<IBBBBB",
                  ("custom_mode", "type", "autopilot", "base_mode",
                   "system_status", "mavlink_version"), 50),
    "SYS_STATUS": (1, "<IIIHHhHHHHHHb",
                   ("onboard_control_sensors_present",
                    "onboard_control_sensors_enabled",
                    "onboard_control_sensors_health", "load",
                    "voltage_battery", "current_battery", "drop_rate_comm",
                    "errors_comm", "errors_count1", "errors_count2",
                    "errors_count3", "errors_count4", "battery_remaining"),
                   124),
    "PARAM_REQUEST_READ": (20, "<hBB16s",
                           ("param_index", "target_system", "target_component",
                            "param_id"), 214),
    "PARAM_REQUEST_LIST": (21, "<BB",
                           ("target_system", "target_component"), 159),
    "PARAM_VALUE": (22, "<fHH16sB",
                    ("param_value", "param_count", "param_index", "param_id",
                     "param_type"), 220),
    "PARAM_SET": (23, "<fBB16sB",
                  ("param_value", "target_system", "target_component",
                   "param_id", "param_type"), 168),
    "ATTITUDE": (30, "<Iffffff",
                 ("time_boot_ms", "roll", "pitch", "yaw", "rollspeed",
                  "pitchspeed", "yawspeed"), 39),
    "LOCAL_POSITION_NED": (32, "<Iffffff",
                           ("time_boot_ms", "x", "y", "z", "vx", "vy", "vz"),
                           185),
    "SERVO_OUTPUT_RAW": (36, "<I8HB8H",
                         ("time_usec", "servo1_raw", "servo2_raw",
                          "servo3_raw", "servo4_raw", "servo5_raw",
                          "servo6_raw", "servo7_raw", "servo8_raw", "port",
                          "servo9_raw", "servo10_raw", "servo11_raw",
                          "servo12_raw", "servo13_raw", "servo14_raw",
                          "servo15_raw", "servo16_raw"), 222),
    "RC_CHANNELS": (65, "<I18HBB",
                    ("time_boot_ms", *[f"chan{i}_raw" for i in range(1, 19)],
                     "chancount", "rssi"), 118),
    "RC_CHANNELS_OVERRIDE": (70, "<8H2B10H",
                             (*[f"chan{i}_raw" for i in range(1, 9)],
                              "target_system", "target_component",
                              *[f"chan{i}_raw" for i in range(9, 19)]), 124),
    "COMMAND_LONG": (76, "<fffffffHBBB",
                     ("param1", "param2", "param3", "param4", "param5",
                      "param6", "param7", "command", "target_system",
                      "target_component", "confirmation"), 152),
    "COMMAND_ACK": (77, "<HBBiBB",
                    ("command", "result", "progress", "result_param2",
                     "target_system", "target_component"), 143),
    "STATUSTEXT": (253, "<B50sHB",
                   ("severity", "text", "id", "chunk_seq"), 83),
    "BLIMP_UWB_STATUS": (14000, "<QfffHBB",
                         ("time_usec", "x_m", "y_m", "z_m", "age_ms",
                          "quality", "valid"), 230),
}

# msgid -> имя (для обратного поиска).
MSG_NAMES: dict[int, str] = {spec[0]: name for name, spec in SPECS.items()}

# MAВ_PARAM_TYPE_REAL32 (common.xml).
MAV_PARAM_TYPE_REAL32 = 9

# MAV_MODE_FLAG_SAFETY_ARMED (HEARTBEAT.base_mode).
MAV_MODE_FLAG_SAFETY_ARMED = 128

# MAV_RESULT_* (COMMAND_ACK.result).
MAV_RESULT = {0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED",
              3: "UNSUPPORTED", 4: "FAILED", 5: "IN_PROGRESS"}

# MAV_SEVERITY -> текст (STATUSTEXT.severity).
MAV_SEVERITY = {0: "EMERGENCY", 1: "ALERT", 2: "CRITICAL", 3: "ERROR",
                4: "WARNING", 5: "NOTICE", 6: "INFO", 7: "DEBUG"}

# MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN: param1=1 reboot, 3 — в bootloader (DFU).
MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246


@dataclass(frozen=True)
class MavFrame:
    """Разобранный кадр: поля — имя -> значение (строки — текст без NUL)."""
    msgid: int
    name: str
    seq: int
    sysid: int
    compid: int
    fields: dict = field(default_factory=dict)


class MavError(Exception):
    """Ошибка сборки кадра (неизвестное сообщение/поле/длина)."""


def build_frame_v2(msgid: int, payload: bytes, seq: int = 0,
                   sysid: int = 255, compid: int = 1) -> bytes:
    """Собрать валидный MAVLink v2 кадр (подпись не используется)."""
    if not (0 <= msgid < 0x1000000):
        raise MavError(f"msgid вне диапазона: {msgid}")
    if len(payload) > 255:
        raise MavError("payload больше 255 байт")
    header = bytes([
        MAVLINK_V2_MAGIC, len(payload), 0x00, 0x00, seq & 0xFF,
        sysid & 0xFF, compid & 0xFF,
        msgid & 0xFF, (msgid >> 8) & 0xFF, (msgid >> 16) & 0xFF,
    ])
    body = header[1:] + payload
    crc = x25_crc(body)
    extra = _crc_extra(msgid)
    if extra is not None:
        crc = x25_crc(bytes([extra]), crc)
    return header + payload + crc.to_bytes(2, "little")


def encode(name: str, fields: dict, seq: int = 0, sysid: int = 255,
           compid: int = 1) -> bytes:
    """Собрать кадр сообщения name с полями fields (MAVLink2, усечение нулей)."""
    spec = SPECS.get(name)
    if spec is None:
        raise MavError(f"неизвестное сообщение {name!r}")
    msgid, fmt, names, _crc = spec
    values = []
    for (count, kind), field_name in zip(_tokens(fmt), names):
        if kind == "s":
            value = fields.get(field_name, "")
            raw = value.encode("ascii", "replace") if isinstance(value, str) \
                else bytes(value)
            values.append(raw[:count].ljust(count, b"\x00"))
        elif kind in ("f", "d"):
            values.append(float(fields.get(field_name, 0.0)))
        else:
            values.append(int(fields.get(field_name, 0)))
    payload = struct.pack(fmt, *values).rstrip(b"\x00")
    return build_frame_v2(msgid, payload, seq=seq, sysid=sysid, compid=compid)


def _tokens(fmt: str) -> list[tuple[int, str]]:
    """Разложить формат struct на токены ПОЛЕЙ; 'Ns' — одно поле, 'NB' — N."""
    out: list[tuple[int, str]] = []
    body = fmt.lstrip("<>=!@")
    i = 0
    while i < len(body):
        j = i
        while j < len(body) and body[j].isdigit():
            j += 1
        count = int(body[i:j] or "1")
        kind = body[j]
        i = j + 1
        if kind == "s":
            out.append((count, "s"))
        else:
            out.extend([(1, kind)] * count)
    return out


def _crc_extra(msgid: int) -> int | None:
    name = MSG_NAMES.get(msgid)
    return SPECS[name][3] if name else None


class MavlinkParser:
    """Инкрементальный парсер MAVLink v1/v2 потока (устойчив к мусору).

    Кадры известных сообщений проверяются по CRC (crc_extra из SPECS);
    неизвестные msgid пропускаются без проверки (crc неизвестен).
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.bad_crc = 0
        self.resyncs = 0
        self.frames_total = 0

    def feed(self, data: bytes) -> list[MavFrame]:
        """Добавить сырые байты; вернуть разобранные кадры."""
        self._buf.extend(data)
        frames: list[MavFrame] = []
        while self._buf:
            magic = self._buf[0]
            if magic == MAVLINK_V2_MAGIC:
                hdr_len, len_off = 10, 1
            elif magic == MAVLINK_V1_MAGIC:
                hdr_len, len_off = 6, 1
            else:
                self._buf.pop(0)
                self.resyncs += 1
                continue
            if len(self._buf) < 2:
                break
            payload_len = self._buf[len_off]
            total = hdr_len + payload_len + 2
            if magic == MAVLINK_V2_MAGIC and len(self._buf) >= 3 and \
                    (self._buf[2] & 0x01):
                total += 13  # подпись
            if len(self._buf) < total:
                break
            raw = bytes(self._buf[:total])
            if magic == MAVLINK_V2_MAGIC:
                msgid = raw[7] | (raw[8] << 8) | (raw[9] << 16)
                seq, sysid, compid = raw[4], raw[5], raw[6]
                payload = raw[10:10 + payload_len]
                ck_off = 10 + payload_len
            else:
                msgid = raw[5]
                seq, sysid, compid = raw[2], raw[3], raw[4]
                payload = raw[6:6 + payload_len]
                ck_off = 6 + payload_len
            stored_crc = raw[ck_off] | (raw[ck_off + 1] << 8)
            extra = _crc_extra(msgid)
            if extra is not None:
                crc = x25_crc(raw[1:ck_off])
                crc = x25_crc(bytes([extra]), crc)
                if crc != stored_crc:
                    self.bad_crc += 1
                    self._buf.pop(0)  # фиктивная граница — сдвигаемся
                    self.resyncs += 1
                    continue
            self._buf[:total] = b""
            self.frames_total += 1
            frames.append(self._decode(msgid, seq, sysid, compid, payload))
        return frames

    @staticmethod
    def _decode(msgid: int, seq: int, sysid: int, compid: int,
                payload: bytes) -> MavFrame:
        name = MSG_NAMES.get(msgid)
        if name is None:
            return MavFrame(msgid, f"#{msgid}", seq, sysid, compid, {})
        _msgid, fmt, names, _crc = SPECS[name]
        size = struct.calcsize(fmt)
        padded = payload + b"\x00" * max(0, size - len(payload))
        values = struct.unpack(fmt, padded[:size])
        fields: dict = {}
        index = 0
        for count, kind in _tokens(fmt):
            value = values[index]
            field_name = names[index]
            index += 1
            if kind == "s":
                fields[field_name] = value.rstrip(b"\x00").decode(
                    "ascii", "replace")
            else:
                fields[field_name] = value
        return MavFrame(msgid, name, seq, sysid, compid, fields)
