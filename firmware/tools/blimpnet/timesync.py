"""blimpnet: синхронизация времени узлов (v1) — зеркало net_timesync.hpp.

Модель мастер/слейв (NTP-lite, одна пара запрос/ответ):
    TIME_SYNC_REQ  (0x08): [0..4] t1 u32 LE — часы слейва при отправке;
    TIME_SYNC_RESP (0x09): [0..4] t1 (эхо), [4..8] t2, [8..12] t3 — часы
                           мастера при приёме/ответе.
offset = ((t2-t1)+(t3-t4))/2 (мастер минус слейв), delay = (t4-t1)-(t3-t2).
Сетевое время: network_time(local) = local + offset (wraparound u32 мс).
Спецификация: docs/p2p-network.md («time sync»).
"""

from __future__ import annotations

# 1:1 с src/core/net/net_timesync.hpp.
TIME_SYNC_REQ_LEN = 4
TIME_SYNC_RESP_LEN = 12
MAX_DELAY_MS = 100        # outlier: RTT выше — мимо
STALE_MS = 10000          # рассинхрон без свежих образцов
STEP_THRESHOLD_MS = 1000  # скачок offset -> step


def make_time_sync_request(t1: int) -> bytes:
    """Payload TIME_SYNC_REQ с t1 (мс, u32)."""
    return (t1 & 0xFFFFFFFF).to_bytes(4, "little")


def parse_time_sync_request(data: bytes) -> int | None:
    """t1 из payload; None — не по схеме."""
    if data is None or len(data) != TIME_SYNC_REQ_LEN:
        return None
    return int.from_bytes(data, "little")


def make_time_sync_response(t1: int, t2: int, t3: int) -> bytes:
    """Payload TIME_SYNC_RESP (эхо t1 + часы мастера t2/t3)."""
    return b"".join((v & 0xFFFFFFFF).to_bytes(4, "little") for v in (t1, t2, t3))


def parse_time_sync_response(data: bytes) -> tuple[int, int, int] | None:
    """(t1, t2, t3) из payload; None — не по схеме."""
    if data is None or len(data) != TIME_SYNC_RESP_LEN:
        return None
    return tuple(int.from_bytes(data[i:i + 4], "little") for i in (0, 4, 8))


def _i32(value: int) -> int:
    """Приведение к int32 (wraparound-арифметика разниц)."""
    value &= 0xFFFFFFFF
    return value - 0x100000000 if value >= 0x80000000 else value


class TimeSyncClient:
    """Клиент синхронизации (слейв): образцы, outlier'ы, stale, step.

    Сценарии 1:1 с tests/test_net_timesync.cpp.
    """

    def __init__(self) -> None:
        self._offset_ms = 0
        self._last_sample_ms = 0
        self._pending_t1: int | None = None
        self._synced = False
        self._steps = 0
        self._samples = 0
        self._rejects = 0

    def make_request(self, local_now_ms: int) -> bytes:
        """TIME_SYNC_REQ с t1 = local_now_ms (запоминается для проверки)."""
        self._pending_t1 = local_now_ms & 0xFFFFFFFF
        return make_time_sync_request(self._pending_t1)

    def on_response(self, data: bytes, local_now_ms: int) -> bool:
        """Обработка TIME_SYNC_RESP. False — образец отклонён."""
        parsed = parse_time_sync_response(data)
        if parsed is None:
            self._rejects += 1
            return False
        t1, t2, t3 = parsed
        if self._pending_t1 is None or t1 != self._pending_t1:
            self._rejects += 1  # не на наш запрос (повтор/подделка/устаревший)
            return False
        self._pending_t1 = None
        t4 = local_now_ms & 0xFFFFFFFF
        delay = _i32(t4 - t1) - _i32(t3 - t2)
        if delay < 0 or delay > MAX_DELAY_MS:
            self._rejects += 1
            return False
        offset_sum = _i32(t2 - t1) + _i32(t3 - t4)
        # Деление с усечением к нулю (как в C++), не floor-деление.
        offset = offset_sum // 2 if offset_sum >= 0 else -((-offset_sum) // 2)
        if self._synced and abs(offset - self._offset_ms) > STEP_THRESHOLD_MS:
            self._steps += 1  # рассинхрон: скачок — переключаемся «шагом»
        self._offset_ms = offset
        self._synced = True
        self._last_sample_ms = local_now_ms & 0xFFFFFFFF
        self._samples += 1
        return True

    def is_synced(self, local_now_ms: int) -> bool:
        """Синхронизирован ли узел: свежие образцы (не старше STALE_MS)."""
        return self._synced and \
            (local_now_ms - self._last_sample_ms) & 0xFFFFFFFF <= STALE_MS

    def network_time(self, local_now_ms: int) -> int:
        """Сетевое время (мс, wraparound u32): local + offset до мастера."""
        return (local_now_ms + self._offset_ms) & 0xFFFFFFFF

    @property
    def offset_ms(self) -> int:
        return self._offset_ms

    @property
    def step_count(self) -> int:
        return self._steps

    @property
    def sample_count(self) -> int:
        return self._samples

    @property
    def reject_count(self) -> int:
        return self._rejects

    def reset(self) -> None:
        self.__init__()
