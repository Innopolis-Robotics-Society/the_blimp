"""blimpnet: QoS v1 — классы трафика и TX-очередь с приоритетами.

Зеркало src/core/net/net_qos.hpp (1:1): классы BULK < TELEMETRY < COMMAND <
CRITICAL; TxQueue — пул kCAPACITY слотов, строгий приоритет при выдаче,
перегрузка — вытесняется самый старый кадр самого низкого класса строго ниже
входящего (Bulk первым). Спецификация: docs/p2p-network.md («QoS/приоритеты»).
"""

from __future__ import annotations

from .codec import (
    HEADER_LEN,
    CLASS_MASK,
    FLAG_CLASS_SHIFT,
    MAX_FRAME_LEN,
    OFF_TYPE,
    OFF_TYPE_V1,
    OFF_VER_FLAGS,
    PROTO_VERSION_1,
    VERSION_MASK,
    VERSION_SHIFT,
    TrafficClass,
    class_of_type,
)

# 1:1 с src/core/net/net_qos.hpp.
CAPACITY = 8


def class_of_frame(frame: bytes) -> TrafficClass:
    """Класс кадра по его проводным байтам (v1 — биты [3..2], v0 — из типа)."""
    if frame is None or len(frame) < HEADER_LEN:
        return TrafficClass.BULK
    ver = (frame[OFF_VER_FLAGS] & VERSION_MASK) >> VERSION_SHIFT
    if ver == PROTO_VERSION_1:
        return TrafficClass((frame[OFF_VER_FLAGS] & CLASS_MASK) >> FLAG_CLASS_SHIFT)
    return class_of_type(frame[OFF_TYPE])


class TxQueue:
    """Пул исходящих кадров с приоритетной выдачей и дисциплиной дропов.

    pop() — строгий приоритет классов (Critical > Command > Telemetry > Bulk),
    внутри класса — FIFO. push() при перегрузке вытесняет самый старый кадр
    самого низкого класса строго ниже входящего; вытеснять некого — дропается
    входящий. restore() — возврат кадра из последнего pop() (бэкпрешер).
    """

    def __init__(self) -> None:
        self._slots: list[tuple[TrafficClass, int, bytes] | None] = \
            [None] * CAPACITY
        self._next_seq = 0
        self._last_seq = 0
        self._dropped = [0, 0, 0, 0]

    def push(self, cls: TrafficClass, frame: bytes) -> bool:
        """Постановка кадра. False — кадр отброшен (перегрузка)."""
        frame = bytes(frame)
        if not frame or len(frame) > MAX_FRAME_LEN:
            return False
        if self.size() == CAPACITY:
            victim = self._pick_victim(cls)
            if victim is None:
                self._dropped[int(cls)] += 1
                return False
            self._dropped[int(self._slots[victim][0])] += 1
            self._slots[victim] = None
        idx = self._free_slot()
        self._slots[idx] = (cls, self._next_seq, frame)
        self._next_seq += 1
        return True

    def pop(self) -> tuple[TrafficClass, bytes] | None:
        """Следующий кадр (приоритет классов, FIFO внутри); None — пусто."""
        best = None
        for i, slot in enumerate(self._slots):
            if slot is None:
                continue
            if best is None or (int(slot[0]), -slot[1]) > \
                    (int(self._slots[best][0]), -self._slots[best][1]):
                best = i
        if best is None:
            return None
        cls, seq, frame = self._slots[best]
        self._slots[best] = None
        self._last_seq = seq  # для restore(): возврат со старым seq
        return cls, frame

    def restore(self, cls: TrafficClass, frame: bytes) -> bool:
        """Возврат кадра из последнего pop(): порядок внутри класса сохраняется
        точно (кадр получает свой старый seq)."""
        frame = bytes(frame)
        if not frame or len(frame) > MAX_FRAME_LEN:
            return False
        if self.size() == CAPACITY:
            self._dropped[int(cls)] += 1
            return False
        idx = self._free_slot()
        self._slots[idx] = (cls, self._last_seq, frame)
        return True

    def size(self, cls: TrafficClass | None = None) -> int:
        if cls is None:
            return sum(1 for s in self._slots if s is not None)
        return sum(1 for s in self._slots if s is not None and s[0] == cls)

    def dropped(self, cls: TrafficClass | None = None) -> int:
        if cls is None:
            return sum(self._dropped)
        return self._dropped[int(cls)]

    def clear(self) -> None:
        self.__init__()

    # ==================== Внутренняя кухня (1:1 с C++) ====================

    def _free_slot(self) -> int:
        for i, slot in enumerate(self._slots):
            if slot is None:
                return i
        raise RuntimeError("queue full")  # недостижимо после evict

    def _pick_victim(self, cls: TrafficClass) -> int | None:
        """Самый старый кадр самого низкого класса строго ниже входящего."""
        victim = None
        for i, slot in enumerate(self._slots):
            if slot is None or slot[0] >= cls:
                continue
            if victim is None or (slot[0], slot[1]) < \
                    (self._slots[victim][0], self._slots[victim][1]):
                victim = i
        return victim
