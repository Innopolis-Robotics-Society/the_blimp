"""Декодер CRSF-кадров (ExpressLRS/CRSF протокол приёмника).

Кадр: [sync 0xC8|0xEE][len][type][payload...][crc8], где len = длина
(type+payload+crc), CRC-8 полином 0xD5 начиная с type.

Используется fleet monitor для статистики: LQ/RSSI из кадра Link Statistics
(тип 0x14), счётчики кадров по типам.
"""

from __future__ import annotations

from dataclasses import dataclass

CRSF_SYNC = (0xC8, 0xEE)
CRSF_MAX_LEN = 64

# Типы кадров (subset, используется для подписей в статистике)
FRAME_GPS = 0x02
FRAME_BATTERY = 0x08
FRAME_VARIO = 0x0B
FRAME_BARO_ALT = 0x09
FRAME_LINK_STATISTICS = 0x14
FRAME_RC_CHANNELS = 0x16
FRAME_ATTITUDE = 0x1E
FRAME_FLIGHT_MODE = 0x21

FRAME_NAMES = {
    FRAME_GPS: "GPS", FRAME_BATTERY: "BAT", FRAME_VARIO: "VARIO",
    FRAME_BARO_ALT: "BARO", FRAME_LINK_STATISTICS: "LINK",
    FRAME_RC_CHANNELS: "RC", FRAME_ATTITUDE: "ATT",
    FRAME_FLIGHT_MODE: "FMODE",
}


def crc8(data: bytes) -> int:
    """CRC-8/MAXIM-DALLAS (poly 0xD5), init 0 — как в CRSF/ExpressLRS."""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


@dataclass(frozen=True)
class CrsfFrame:
    frame_type: int
    payload: bytes

    @property
    def name(self) -> str:
        return FRAME_NAMES.get(self.frame_type, f"0x{self.frame_type:02x}")


@dataclass(frozen=True)
class LinkStats:
    """Декодированный кадр Link Statistics (0x14), 10 байт payload."""
    uplink_rssi1: int     # dBm (значение в кадре со знаком минус)
    uplink_rssi2: int
    uplink_lq: int        # %, качество линка GND<-AIR
    uplink_snr: int
    active_antenna: int
    rf_mode: int
    tx_power: int
    downlink_rssi: int
    downlink_lq: int
    downlink_snr: int


def decode_link_stats(frame: CrsfFrame) -> LinkStats | None:
    if frame.frame_type != FRAME_LINK_STATISTICS or len(frame.payload) != 10:
        return None
    p = frame.payload
    return LinkStats(
        uplink_rssi1=-p[0], uplink_rssi2=-p[1], uplink_lq=p[2],
        uplink_snr=int.from_bytes(bytes([p[3]]), "little", signed=True),
        active_antenna=p[4], rf_mode=p[5], tx_power=p[6],
        downlink_rssi=-p[7], downlink_lq=p[8],
        downlink_snr=int.from_bytes(bytes([p[9]]), "little", signed=True),
    )


class CrsfParser:
    """Инкрементальный парсер CRSF-потока (устойчив к мусору/обрезке)."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.bad_crc = 0
        self.resyncs = 0

    def feed(self, data: bytes) -> list[CrsfFrame]:
        """Добавить сырые байты; вернуть список завершённых валидных кадров."""
        self._buf.extend(data)
        frames: list[CrsfFrame] = []
        while True:
            # ищем sync-байт
            while self._buf and self._buf[0] not in CRSF_SYNC:
                self._buf.pop(0)
                self.resyncs += 1
            if len(self._buf) < 2:
                break
            length = self._buf[1]
            if not (2 <= length <= CRSF_MAX_LEN - 2):
                self._buf.pop(0)  # фиктивный sync
                self.resyncs += 1
                continue
            total = 2 + length  # sync + len + (type+payload+crc)
            if len(self._buf) < total:
                break
            raw = bytes(self._buf[:total])
            body = raw[2:-1]           # type+payload
            if crc8(body) != raw[-1]:
                self.bad_crc += 1
                self._buf.pop(0)       # сдвигаемся на байт и ищем дальше
                self.resyncs += 1
                continue
            frames.append(CrsfFrame(frame_type=body[0], payload=body[1:]))
            del self._buf[:total]
        return frames
