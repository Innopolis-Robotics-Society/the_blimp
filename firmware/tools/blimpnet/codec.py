"""blimpnet: кодек кадра — Python-зеркало C++ ядра (src/core/net/).

Байт-в-байт совместимость с C++: одни и те же golden-векторы проверяются в
tests/test_net_golden.cpp и tools/blimpnet/tests/test_golden.py.

Кадр v0 (little-endian):
    [0]     sync = 0xAA
    [1]     ver/flags: [7..6] версия (0), [5] need_ack, [4] fragment
    [2:4]   src (u16 LE)
    [4:6]   dst (u16 LE; 0xFFFF — broadcast)
    [6]     ttl
    [7]     type
    [8:10]  seq (u16 LE)
    [10]    len (0..240)
    [11:]   payload
    [11+len:13+len] crc16 (CRC-16/CCITT-FALSE, LE) по заголовку+payload

Кадр v1 (версия = 1): тот же кадр с полем next_hop после dst (заголовок 13
байт), биты [3..2] ver/flags — класс QoS; len в смещении 12. Версии 2..3
зарезервированы. Спецификация: docs/p2p-network.md.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum

# Константы кадра (1:1 с src/core/net/net_types.hpp).
SYNC = 0xAA
MAX_PAYLOAD = 240
HEADER_LEN = 11
HEADER_LEN_V1 = 13
CRC_LEN = 2
MAX_FRAME_LEN = HEADER_LEN_V1 + MAX_PAYLOAD + CRC_LEN  # 255 (буферный потолок)
MAX_FRAME_LEN_V0 = HEADER_LEN + MAX_PAYLOAD + CRC_LEN  # 253

OFF_SYNC = 0
OFF_VER_FLAGS = 1
OFF_SRC = 2
OFF_DST = 4
OFF_TTL = 6
OFF_TYPE = 7
OFF_SEQ = 8
OFF_LEN = 10

# Смещения заголовка v1 (после dst добавлено next_hop).
OFF_NEXT_HOP_V1 = 6
OFF_TTL_V1 = 8
OFF_TYPE_V1 = 9
OFF_SEQ_V1 = 10
OFF_LEN_V1 = 12

PROTO_VERSION_0 = 0
PROTO_VERSION_1 = 1
PROTO_VERSION_AUTO = 0xFF

VERSION_SHIFT = 6
VERSION_MASK = 0xC0
FLAG_NEED_ACK = 0x20
FLAG_FRAGMENT = 0x10
FLAG_CLASS_SHIFT = 2
CLASS_MASK = 0x0C

NODE_BASE = 0x0000  # база/земля
NODE_BROADCAST = 0xFFFF  # всем
SEQ_INVALID = 0xFFFF


class MsgType(IntEnum):
    """Типы сообщений (см. таблицу в docs/p2p-network.md)."""

    HELLO = 0x01
    PING = 0x02
    PONG = 0x03
    ACK = 0x04
    CHANNEL_SWITCH = 0x05
    RPC_REQUEST = 0x06
    RPC_RESPONSE = 0x07
    TIME_SYNC_REQ = 0x08
    TIME_SYNC_RESP = 0x09
    TELEMETRY = 0x10
    COMMAND = 0x11
    MISSION = 0x12
    LOG = 0x20
    FILE_START = 0x30
    FILE_CHUNK = 0x31
    FILE_END = 0x32
    ECHO = 0x7E
    RESERVED = 0x7F


class TrafficClass(IntEnum):
    """Классы трафика QoS (порядок = приоритет: 3 — самый срочный)."""

    BULK = 0
    TELEMETRY = 1
    COMMAND = 2
    CRITICAL = 3


def class_of_type(msg_type: int) -> TrafficClass:
    """Класс трафика по типу сообщения (1:1 с net_types.hpp)."""
    if msg_type == MsgType.ACK:
        return TrafficClass.CRITICAL
    if msg_type in (MsgType.COMMAND, MsgType.RPC_REQUEST, MsgType.RPC_RESPONSE,
                    MsgType.CHANNEL_SWITCH, MsgType.TIME_SYNC_REQ,
                    MsgType.TIME_SYNC_RESP):
        return TrafficClass.COMMAND
    if msg_type in (MsgType.TELEMETRY, MsgType.PING, MsgType.PONG,
                    MsgType.HELLO, MsgType.ECHO):
        return TrafficClass.TELEMETRY
    return TrafficClass.BULK


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, без отражения/xorout."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass
class Frame:
    """Кадр blimpnet: поля 1:1 как на проводе (next_hop — только v1)."""

    ver_flags: int = 0
    src: int = 0
    dst: int = 0
    next_hop: int = NODE_BROADCAST
    ttl: int = 0
    type: int = 0  # noqa: A003 — имя поля на проводе
    seq: int = 0
    payload: bytes = b""

    @property
    def len(self) -> int:  # noqa: A003 — имя поля на проводе
        return len(self.payload)

    @property
    def version(self) -> int:
        return (self.ver_flags & VERSION_MASK) >> VERSION_SHIFT

    @version.setter
    def version(self, ver: int) -> None:
        self.ver_flags = (self.ver_flags & ~VERSION_MASK) | \
            ((ver << VERSION_SHIFT) & VERSION_MASK)

    @property
    def need_ack(self) -> bool:
        return bool(self.ver_flags & FLAG_NEED_ACK)

    @need_ack.setter
    def need_ack(self, on: bool) -> None:
        self.ver_flags |= FLAG_NEED_ACK if on else 0
        if not on:
            self.ver_flags &= ~FLAG_NEED_ACK & 0xFF

    @property
    def is_fragment(self) -> bool:
        return bool(self.ver_flags & FLAG_FRAGMENT)

    @is_fragment.setter
    def is_fragment(self, on: bool) -> None:
        self.ver_flags |= FLAG_FRAGMENT if on else 0
        if not on:
            self.ver_flags &= ~FLAG_FRAGMENT & 0xFF

    @property
    def traffic_class(self) -> TrafficClass:
        """Класс QoS (v1 — биты [3..2]; v0 — из типа)."""
        if self.version == PROTO_VERSION_1:
            return TrafficClass((self.ver_flags & CLASS_MASK) >> FLAG_CLASS_SHIFT)
        return class_of_type(self.type)

    @traffic_class.setter
    def traffic_class(self, cls: TrafficClass) -> None:
        self.ver_flags = (self.ver_flags & ~CLASS_MASK) | \
            ((int(cls) << FLAG_CLASS_SHIFT) & CLASS_MASK)


def encode_frame(frame: Frame) -> bytes:
    """Кодирует кадр (v0 или v1 по версии).

    ValueError: payload больше 240 байт или версия 2..3.
    """
    if len(frame.payload) > MAX_PAYLOAD:
        raise ValueError(f"payload {len(frame.payload)} > {MAX_PAYLOAD}")
    ver = frame.version
    if ver not in (PROTO_VERSION_0, PROTO_VERSION_1):
        raise ValueError(f"version {ver} reserved")
    v1 = ver == PROTO_VERSION_1
    hlen = HEADER_LEN_V1 if v1 else HEADER_LEN
    head = bytearray(hlen)
    head[OFF_SYNC] = SYNC
    head[OFF_VER_FLAGS] = frame.ver_flags & 0xFF
    head[OFF_SRC:OFF_SRC + 2] = frame.src.to_bytes(2, "little")
    head[OFF_DST:OFF_DST + 2] = frame.dst.to_bytes(2, "little")
    if v1:
        head[OFF_NEXT_HOP_V1:OFF_NEXT_HOP_V1 + 2] = \
            frame.next_hop.to_bytes(2, "little")
        head[OFF_TTL_V1] = frame.ttl & 0xFF
        head[OFF_TYPE_V1] = frame.type & 0xFF
        head[OFF_SEQ_V1:OFF_SEQ_V1 + 2] = frame.seq.to_bytes(2, "little")
        head[OFF_LEN_V1] = len(frame.payload)
    else:
        head[OFF_TTL] = frame.ttl & 0xFF
        head[OFF_TYPE] = frame.type & 0xFF
        head[OFF_SEQ:OFF_SEQ + 2] = frame.seq.to_bytes(2, "little")
        head[OFF_LEN] = len(frame.payload)
    body = bytes(head) + bytes(frame.payload)
    crc = crc16_ccitt_false(body)
    return body + crc.to_bytes(2, "little")


def decode_frame(data: bytes) -> Frame | None:
    """Декодирует готовый кадр (ESP-NOW/UDP-путь), v0 или v1.

    None: мусор, несовпадение длины, ошибка CRC или версия 2..3.
    Резервные биты ver/flags игнорируются.
    """
    if data is None or not isinstance(data, (bytes, bytearray)):
        return None
    data = bytes(data)
    if len(data) < HEADER_LEN + CRC_LEN or len(data) > MAX_FRAME_LEN:
        return None
    ver_flags = data[OFF_VER_FLAGS]
    ver = (ver_flags & VERSION_MASK) >> VERSION_SHIFT
    v1 = ver == PROTO_VERSION_1
    hlen = HEADER_LEN_V1 if v1 else HEADER_LEN
    if data[OFF_SYNC] != SYNC:
        return None
    plen = data[OFF_LEN_V1 if v1 else OFF_LEN]
    if plen > MAX_PAYLOAD or hlen + plen + CRC_LEN != len(data):
        return None
    body = data[:hlen + plen]
    crc_wire = int.from_bytes(data[hlen + plen:], "little")
    if crc16_ccitt_false(body) != crc_wire:
        return None
    if ver not in (PROTO_VERSION_0, PROTO_VERSION_1):
        return None
    if v1:
        next_hop = int.from_bytes(data[OFF_NEXT_HOP_V1:OFF_NEXT_HOP_V1 + 2],
                                  "little")
        ttl = data[OFF_TTL_V1]
        msg_type = data[OFF_TYPE_V1]
        seq = int.from_bytes(data[OFF_SEQ_V1:OFF_SEQ_V1 + 2], "little")
    else:
        next_hop = NODE_BROADCAST
        ttl = data[OFF_TTL]
        msg_type = data[OFF_TYPE]
        seq = int.from_bytes(data[OFF_SEQ:OFF_SEQ + 2], "little")
    return Frame(
        ver_flags=ver_flags,
        src=int.from_bytes(data[OFF_SRC:OFF_SRC + 2], "little"),
        dst=int.from_bytes(data[OFF_DST:OFF_DST + 2], "little"),
        next_hop=next_hop,
        ttl=ttl,
        type=msg_type,
        seq=seq,
        payload=data[hlen:hlen + plen],
    )


@dataclass
class ParserStats:
    bytes: int = 0  # noqa: A003 — байт подано
    frames_ok: int = 0
    crc_errors: int = 0
    length_errors: int = 0
    version_errors: int = 0
    junk_bytes: int = 0


class StreamParser:
    """Потоковый парсер (UART-путь): сборка кадров с resync после мусора.

    Зеркало Parser из src/core/net/net_codec.hpp: resync по sync-байту после
    любой ошибки CRC/длины, в том числе внутри отброшенного кадра.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.stats = ParserStats()

    def feed(self, data: bytes) -> list[Frame]:
        """Подаёт кусок потока; возвращает готовые кадры."""
        self._buf.extend(data)
        self.stats.bytes += len(data)
        frames: list[Frame] = []
        self._drain(frames)
        return frames

    def _drain(self, out: list[Frame]) -> None:
        """Разбор накопленного (как drain() в C++: после ошибки — resync и
        продолжение сканирования внутри того же вызова; v0 и v1 — по версии
        из ver/flags)."""
        buf = self._buf
        while True:
            # 1. Отбросить мусор до sync-байта.
            start = buf.find(bytes([SYNC]))
            if start < 0:
                self.stats.junk_bytes += len(buf)
                del buf[:]
                return
            if start > 0:
                self.stats.junk_bytes += start
                del buf[:start]
            if len(buf) < HEADER_LEN:
                return
            # 2. Версия и длина payload из заголовка.
            ver = (buf[OFF_VER_FLAGS] & VERSION_MASK) >> VERSION_SHIFT
            v1 = ver == PROTO_VERSION_1
            if v1 and len(buf) < HEADER_LEN_V1:
                return  # заголовок v1 ещё не полон
            hlen = HEADER_LEN_V1 if v1 else HEADER_LEN
            plen = buf[OFF_LEN_V1 if v1 else OFF_LEN]
            if plen > MAX_PAYLOAD:
                self.stats.length_errors += 1
                del buf[:1]
                continue
            total = hlen + plen + CRC_LEN
            if len(buf) < total:
                return
            # 3. CRC по заголовку+payload.
            body = bytes(buf[:hlen + plen])
            crc_wire = int.from_bytes(buf[hlen + plen:total], "little")
            if crc16_ccitt_false(body) != crc_wire:
                self.stats.crc_errors += 1
                del buf[:1]
                continue
            # 4. Валидный кадр (версии 2..3 decode отбрасывает).
            frame = decode_frame(bytes(buf[:total]))
            if frame is None:
                self.stats.version_errors += 1
                del buf[:1]
                continue
            del buf[:total]
            self.stats.frames_ok += 1
            out.append(frame)
