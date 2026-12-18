"""fleet link-test — тест эфира между двумя узлами ESP-NOW.

«То, что мы делали руками»: вгоняем MAVLink-кадры в узел A (serial), слушаем
узел B — и наоборот. В probe-кадрах встроены seq и метка времени (см.
mavframes.build_probe_frame) — обе стороны снимаются одним процессом/одними
часами, поэтому задержка считается честно.

Итог: сколько доставлено, потеряно, min/avg/max задержки, pass/fail.
Порты открываются ТОЛЬКО после безопасной проверки (cli.py -> safeio.probe_port).
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

import mavframes


@dataclass
class DirectionResult:
    """Результат одного направления A->B или B->A."""
    direction: str
    sent: int = 0
    received: int = 0            # уникальные seq
    latencies_ms: list[float] = field(default_factory=list)

    @property
    def lost(self) -> int:
        return max(self.sent - self.received, 0)

    @property
    def delivery(self) -> float:
        return self.received / self.sent if self.sent else 0.0

    @property
    def min_ms(self) -> float:
        return min(self.latencies_ms) if self.latencies_ms else float("nan")

    @property
    def avg_ms(self) -> float:
        return sum(self.latencies_ms) / len(self.latencies_ms) if self.latencies_ms else float("nan")

    @property
    def max_ms(self) -> float:
        return max(self.latencies_ms) if self.latencies_ms else float("nan")


@dataclass
class LinkReport:
    a2b: DirectionResult
    b2a: DirectionResult
    min_delivery: float = 0.9
    max_latency_ms: float = 1000.0

    @property
    def passed(self) -> bool:
        for d in (self.a2b, self.b2a):
            if d.delivery < self.min_delivery:
                return False
            if d.latencies_ms and d.max_ms > self.max_latency_ms:
                return False
        return True

    def format(self) -> str:
        lines = []
        for d in (self.a2b, self.b2a):
            lines.append(
                f"{d.direction}: отправлено {d.sent}, доставлено {d.received} "
                f"({d.delivery * 100:.1f}%), потеряно {d.lost}, "
                f"задержка min/avg/max {d.min_ms:.1f}/{d.avg_ms:.1f}/{d.max_ms:.1f} мс"
                if d.latencies_ms else
                f"{d.direction}: отправлено {d.sent}, доставлено 0 (100% потеряно)")
        lines.append(f"вердикт: {'PASS' if self.passed else 'FAIL'} "
                     f"(порог: доставка >= {self.min_delivery * 100:.0f}%, "
                     f"задержка <= {self.max_latency_ms:.0f} мс)")
        return "\n".join(lines)


def _pump_rx(ser, parser: mavframes.MavlinkParser, got: dict[int, float],
             now_ms) -> None:
    """Считать доступные байты из порта-приёмника, заполнить seq -> задержка."""
    data = ser.read(4096)
    if not data:
        return
    for frame in parser.feed(data):
        probe = mavframes.match_probe(frame)
        if probe is not None:
            seq, sent_ms = probe
            if seq not in got:
                got[seq] = (now_ms() & 0xFFFFFFFF) - sent_ms


def _one_direction(tx, rx, name: str, frames: int, gap_s: float,
                   drain_s: float, now_ms) -> DirectionResult:
    """Прогнать frames probe-кадров из tx в rx, замерить доставку/задержку."""
    result = DirectionResult(direction=name)
    parser = mavframes.MavlinkParser()
    got: dict[int, float] = {}

    # выбросить мусор, накопленный до теста
    try:
        rx.reset_input_buffer()
    except Exception:  # noqa: BLE001 — фейковый порт в тестах
        pass

    for seq in range(frames):
        tx.write(mavframes.build_probe_frame(seq, now_ms() & 0xFFFFFFFF))
        result.sent += 1
        _pump_rx(rx, parser, got, now_ms)
        if gap_s:
            time.sleep(gap_s)

    deadline = time.monotonic() + drain_s
    while time.monotonic() < deadline:
        _pump_rx(rx, parser, got, now_ms)
        if len(got) >= frames:
            break
        time.sleep(0.005)

    result.received = len(got)
    result.latencies_ms = sorted(got.values())
    return result


def run_link_test(ser_a, ser_b, frames: int = 50, gap_s: float = 0.02,
                  drain_s: float = 1.0, min_delivery: float = 0.9,
                  max_latency_ms: float = 1000.0) -> LinkReport:
    """Тест эфира в обе стороны (порты уже открыты)."""
    now_ms = lambda: int(time.monotonic() * 1000.0)  # noqa: E731
    a2b = _one_direction(ser_a, ser_b, "A->B", frames, gap_s, drain_s, now_ms)
    b2a = _one_direction(ser_b, ser_a, "B->A", frames, gap_s, drain_s, now_ms)
    return LinkReport(a2b=a2b, b2a=b2a, min_delivery=min_delivery,
                      max_latency_ms=max_latency_ms)
