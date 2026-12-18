"""Сборка и разбор MAVLink v2 кадров (без внешних зависимостей).

Используется fleet monitor / link-test / cmd. Контрольная сумма — CRC-16/MCRF4XX
(X.25) по байтам от len до конца payload плюс crc_extra сообщения
(см. https://mavlink.io/en/guide/serialization.html).

Pymavlink НЕ требуется: таблица CRC_EXTRA покрывает сообщения, которые мы
генерируем/валидируем (probe-кадры link-test — HEARTBEAT). Остальные кадры
считаются структурно валидными без проверки checksum (crc_ok=None).

Probe-кадр link-test — обычный HEARTBEAT (msgid 0) с «магией» в payload
(порядок полей — как на проводе MAVLink: custom_mode (u32 LE) первым):
  [0:4]=метка времени мс [4]=0x5A [5]=0x5B [6]=seq [7]=0x5C [8]=0x5D
Такой кадр валиден для прошивки (проходит проверку CRC), но однозначно
отличается от «настоящих» HEARTBEAT в потоке.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

MAVLINK_V2_MAGIC = 0xFD
MAVLINK_V1_MAGIC = 0xFE

# msgid -> crc_extra (только используемые/проверяемые нами; common.xml)
CRC_EXTRA = {
    0: 50,    # HEARTBEAT
    30: 39,   # ATTITUDE
    74: 20,   # VFR_HUD
    76: 152,  # COMMAND_LONG
    77: 143,  # COMMAND_ACK
    253: 83,  # STATUSTEXT
}

MSG_NAMES = {
    0: "HEARTBEAT", 1: "SYS_STATUS", 4: "PING", 24: "GPS_RAW_INT",
    27: "RAW_IMU", 30: "ATTITUDE", 32: "LOCAL_POSITION_NED",
    33: "GLOBAL_POSITION_INT", 35: "RC_CHANNELS_RAW", 36: "SERVO_OUTPUT_RAW",
    74: "VFR_HUD", 76: "COMMAND_LONG", 77: "COMMAND_ACK", 253: "STATUSTEXT",
}

PROBE_MAGIC = (0x5A, 0x5B, 0x5C, 0x5D)

# ---------------------------------------------------------------- телеметрия

# msgid -> (имя, struct-формат LE, имена полей) — только нужные нам сообщения
# (common.xml, порядок полей как на проводе):
TELEMETRY_SPECS: dict[int, tuple[str, str, tuple[str, ...]]] = {
    0: ("HEARTBEAT", "<IBBBBB",
        ("custom_mode", "type", "autopilot", "base_mode",
         "system_status", "mavlink_version")),
    30: ("ATTITUDE", "<Iffffff",
         ("time_boot_ms", "roll", "pitch", "yaw",
          "rollspeed", "pitchspeed", "yawspeed")),
    32: ("LOCAL_POSITION_NED", "<Iffffff",
         ("time_boot_ms", "x", "y", "z", "vx", "vy", "vz")),
    33: ("GLOBAL_POSITION_INT", "<IiiiihhhH",
         ("time_boot_ms", "lat", "lon", "alt", "relative_alt",
          "vx", "vy", "vz", "hdg")),
    74: ("VFR_HUD", "<ffffhH",
         ("airspeed", "groundspeed", "alt", "climb", "heading", "throttle")),
}


def decode_telemetry(frame: MavlinkFrame) -> dict | None:
    """Расшифровать поля телеметрии из кадра (только известные сообщения).

    Возвращает {"name": имя, "values": {поле: значение}} либо None,
    если сообщение не телеметрическое или payload короче ожидаемого.
    """
    spec = TELEMETRY_SPECS.get(frame.msgid)
    if spec is None:
        return None
    name, fmt, fields = spec
    size = struct.calcsize(fmt)
    if len(frame.payload) < size:
        return None
    values = struct.unpack_from(fmt, frame.payload)
    return {"name": name, "values": dict(zip(fields, values))}


def x25_crc(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/MCRF4XX (X.25) с накоплением — как mavlink_crc_accumulate."""
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


@dataclass(frozen=True)
class MavlinkFrame:
    msgid: int
    payload: bytes
    seq: int
    sysid: int
    compid: int
    crc_ok: bool | None  # None = не проверялся (нет crc_extra в таблице)

    @property
    def name(self) -> str:
        return MSG_NAMES.get(self.msgid, f"#{self.msgid}")


def build_frame_v2(msgid: int, payload: bytes, seq: int = 0,
                   sysid: int = 255, compid: int = 1) -> bytes:
    """Собрать валидный MAVLink v2 кадр (подпись не используется)."""
    if not (0 <= msgid < 0x1000000):
        raise ValueError(f"msgid вне диапазона: {msgid}")
    if len(payload) > 255:
        raise ValueError("payload больше 255 байт")
    header = bytearray([
        MAVLINK_V2_MAGIC, len(payload), 0x00, 0x00, seq & 0xFF,
        sysid & 0xFF, compid & 0xFF,
        msgid & 0xFF, (msgid >> 8) & 0xFF, (msgid >> 16) & 0xFF,
    ])
    body = bytes(header[1:]) + payload
    crc = x25_crc(body)
    extra = CRC_EXTRA.get(msgid)
    if extra is not None:
        crc = x25_crc(bytes([extra]), crc)
    return bytes(header) + payload + crc.to_bytes(2, "little")


def build_probe_frame(seq: int, ms: int) -> bytes:
    """Probe-кадр для link-test (см. докстринг модуля)."""
    payload = (ms & 0xFFFFFFFF).to_bytes(4, "little") + bytes([
        PROBE_MAGIC[0], PROBE_MAGIC[1], seq & 0xFF,
        PROBE_MAGIC[2], PROBE_MAGIC[3],
    ])
    return build_frame_v2(0, payload, seq=seq)


def match_probe(frame: MavlinkFrame) -> tuple[int, int] | None:
    """Если кадр — наш probe: вернуть (seq, метка времени мс)."""
    if frame.msgid != 0 or len(frame.payload) != 9:
        return None
    p = frame.payload
    if (p[4], p[5], p[7], p[8]) != PROBE_MAGIC:
        return None
    return p[6], int.from_bytes(p[0:4], "little")


class MavlinkParser:
    """Инкрементальный парсер MAVLink v1/v2 потока (устойчив к мусору)."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.bad_crc = 0
        self.resyncs = 0

    def feed(self, data: bytes) -> list[MavlinkFrame]:
        """Добавить сырые байты; вернуть список кадров (структура валидна)."""
        self._buf.extend(data)
        frames: list[MavlinkFrame] = []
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
            if magic == MAVLINK_V2_MAGIC and len(self._buf) >= 3 and (self._buf[2] & 0x01):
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
            extra = CRC_EXTRA.get(msgid)
            crc_ok: bool | None = None
            if extra is not None:
                crc = x25_crc(raw[1:ck_off])
                crc = x25_crc(bytes([extra]), crc)
                crc_ok = crc == stored_crc
                if not crc_ok:
                    self.bad_crc += 1
                    self._buf.pop(0)  # фиктивная граница — сдвигаемся
                    self.resyncs += 1
                    continue
            frames.append(MavlinkFrame(msgid=msgid, payload=payload, seq=seq,
                                       sysid=sysid, compid=compid, crc_ok=crc_ok))
            del self._buf[:total]
        return frames
