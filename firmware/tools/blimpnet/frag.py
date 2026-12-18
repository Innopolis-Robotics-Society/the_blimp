"""blimpnet: фрагментация/сборка больших сообщений — зеркало net_frag.hpp.

Сообщение длиннее MAX_PAYLOAD режется на фрагменты. Кадр-фрагмент:
    - type = исходный тип сообщения, флаг fragment=1;
    - payload = [type (исходный)][idx 0..total-1][total][chunk...].

Не-последние чанки — строго FRAG_CHUNK_SIZE байт; длина сообщения =
(total-1) * FRAG_CHUNK_SIZE + len(последнего чанка). Сборка — по ключу
(src, type): в полёте допускается одно фрагментированное сообщение каждого
типа от каждого src (v0-ограничение). Каждый фрагмент — обычный кадр: свой
seq, свой ACK, свой дедуп.
"""

from __future__ import annotations

from dataclasses import dataclass

from .codec import MAX_PAYLOAD, FLAG_FRAGMENT, Frame, MsgType

# 1:1 с src/core/net/net_frag.hpp.
FRAG_HEADER_LEN = 3
FRAG_CHUNK_SIZE = MAX_PAYLOAD - FRAG_HEADER_LEN  # 237
MAX_FRAGMENTS = 5
MAX_MESSAGE_LEN = 1024
REASM_TIMEOUT_MS = 5000


def frag_count(length: int) -> int:
    """Число фрагментов для сообщения длины length (> 0)."""
    return (length + FRAG_CHUNK_SIZE - 1) // FRAG_CHUNK_SIZE


def make_frag_payload(msg_type: int, data: bytes, idx: int) -> bytes:
    """Payload фрагмента idx. ValueError: неверные аргументы/длина."""
    if not data or len(data) > MAX_MESSAGE_LEN:
        raise ValueError(f"bad message length {len(data)}")
    total = frag_count(len(data))
    if total > MAX_FRAGMENTS or idx >= total:
        raise ValueError(f"bad fragment index {idx} of {total}")
    offset = idx * FRAG_CHUNK_SIZE
    chunk = data[offset:offset + FRAG_CHUNK_SIZE]
    return bytes([msg_type & 0xFF, idx, total]) + chunk


@dataclass
class FragHeader:
    type: int  # noqa: A003
    idx: int
    total: int
    chunk: bytes


def parse_frag_payload(frame: Frame) -> FragHeader | None:
    """Разбирает payload кадра-фрагмента; None: не фрагмент/мусор."""
    if not frame.is_fragment or frame.len < FRAG_HEADER_LEN:
        return None
    msg_type, idx, total = frame.payload[0], frame.payload[1], frame.payload[2]
    chunk = frame.payload[FRAG_HEADER_LEN:]
    if msg_type != frame.type or total == 0 or total > MAX_FRAGMENTS or idx >= total:
        return None
    if idx != total - 1 and len(chunk) != FRAG_CHUNK_SIZE:
        return None
    return FragHeader(type=msg_type, idx=idx, total=total, chunk=chunk)


@dataclass
class Message:
    """Сообщение прикладному слою (зеркало blimp::net::Message)."""

    src: int
    dst: int
    type: int  # noqa: A003
    seq: int
    version: int = 0  # версия протокола кадра (v0/v1)
    was_fragmented: bool = True
    data: bytes = b""


class Reassembler:
    """Сборщик фрагментов (зеркало blimp::net::Reassembler)."""

    def __init__(self, max_slots: int = 2) -> None:
        self._slots: dict[tuple[int, int], dict] = {}
        self._max_slots = max_slots
        self.assembled = 0
        self.dropped = 0

    def push(self, frame: Frame, now_ms: int) -> Message | None:
        """Пуш кадра-фрагмента; None — ещё не собрано/отсечено."""
        fh = parse_frag_payload(frame)
        if fh is None:
            self.dropped += 1
            return None
        msg_len = (fh.total - 1) * FRAG_CHUNK_SIZE + len(fh.chunk)
        if msg_len > MAX_MESSAGE_LEN:
            self.dropped += 1
            return None

        key = (frame.src, fh.type)
        slot = self._slots.get(key)
        if slot is not None and slot["total"] != fh.total:
            del self._slots[key]  # конфликтующая серия — начинаем заново
            slot = None
        if slot is None:
            slot = self._alloc(key)
            slot["total"] = fh.total
        if fh.idx in slot["parts"]:
            return None  # дубликат фрагмента
        slot["parts"][fh.idx] = fh.chunk
        slot["updated_ms"] = now_ms
        if len(slot["parts"]) != fh.total:
            return None

        data = b"".join(slot["parts"][i] for i in range(fh.total))
        del self._slots[key]
        self.assembled += 1
        return Message(
            src=frame.src, dst=frame.dst, type=fh.type, seq=frame.seq,
            version=frame.version, data=data
        )

    def tick(self, now_ms: int) -> None:
        """Протухание неполных сборок."""
        for key in [k for k, s in self._slots.items()
                    if now_ms - s["updated_ms"] > REASM_TIMEOUT_MS]:
            del self._slots[key]
            self.dropped += 1

    def _alloc(self, key: tuple[int, int]) -> dict:
        if len(self._slots) >= self._max_slots:
            # Вытесняем самую старую сборку (LRU по времени обновления).
            oldest = min(self._slots, key=lambda k: self._slots[k]["updated_ms"])
            del self._slots[oldest]
            self.dropped += 1
        slot = {"parts": {}, "total": None, "updated_ms": 0}
        self._slots[key] = slot
        return slot
