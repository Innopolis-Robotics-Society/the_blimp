"""compare — сравнение логов sim vs real (HIL-сверка, hillog v1).

Метрики по каждому общему сигналу (по парным отсчётам, «по тому, что есть
в логе»): RMS расхождения, среднее смещение (bias), макс. |Δ| (и когда),
лаг по взаимной корреляции (кто запаздывает и на сколько). Отсчёты sim
линейно интерполируются на метки времени real (колонка `armed` — ближайший
отсчёт); разница углов (`*_rad`) считается по модулю 2π.

Временные метки приводятся к своему первому отсчёту (t=0 — начало лога);
`t_shift_s` добавляется ко времени sim (тонкая подгонка выставления).
Полный разбор: docs/hil-stand-logging.md.
"""

from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import dataclass, field

from .hillog import HilLog

# Колонки, где линейная интерполяция бессмыслена (0/1): ближайший отсчёт.
NEAREST_COLUMNS = frozenset({"armed"})

# Минимум парных отсчётов для оценки лага.
_MIN_LAG_POINTS = 4


class CompareError(ValueError):
    """Ошибка сравнения (нет пересечения логов и т.п.)."""


@dataclass
class SignalStats:
    """Метрики расхождения одного сигнала (sim − real)."""
    name: str
    n: int = 0                       # парных отсчётов
    rms: float | None = None         # среднеквадратичное расхождение
    bias: float | None = None        # среднее смещение sim − real
    max_abs: float | None = None     # максимум |Δ|
    max_abs_t_us: int | None = None  # когда (t_us лога real)
    lag_s: float | None = None       # > 0 — sim запаздывает


@dataclass
class ComparisonReport:
    """Отчёт сверки sim vs real."""
    sim_rows: int
    real_rows: int
    sim_span_s: float
    real_span_s: float
    overlap_s: float
    t_shift_s: float
    signals: dict[str, SignalStats] = field(default_factory=dict)
    sim_only: tuple[str, ...] = ()    # только в sim (не сравнивались)
    real_only: tuple[str, ...] = ()   # только в real (не сравнивались)
    empty: tuple[str, ...] = ()       # общие, но без парных отсчётов


def _wrap_pi(d: float) -> float:
    """Разница углов в [-π, π)."""
    return (d + math.pi) % (2.0 * math.pi) - math.pi


def _interp(ts: list[float], vs: list[float | int | None], tq: float,
            nearest: bool) -> float | None:
    """Значение ряда (ts — возрастает) в момент tq; вне диапазона/в дыре — None."""
    i = bisect_right(ts, tq) - 1
    if i < 0:
        return None
    t0 = ts[i]
    v0 = vs[i]
    if tq == t0:
        return None if v0 is None else float(v0)
    if i + 1 >= len(ts):
        return None
    t1, v1 = ts[i + 1], vs[i + 1]
    if nearest:
        i_pick = i if (tq - t0) <= (t1 - tq) else i + 1
        i_other = i + 1 if i_pick == i else i
        pick = vs[i_pick] if vs[i_pick] is not None else vs[i_other]
        return None if pick is None else float(pick)
    if v0 is None or v1 is None:
        return None  # интерполяция через дыру в данных недопустима
    frac = (tq - t0) / (t1 - t0)
    return float(v0) + frac * (float(v1) - float(v0))


def _lag_s(real: list[float], sim: list[float], dt_s: float,
           lag_max_s: float) -> float | None:
    """Лаг по взаимной корреляции, с (> 0 — sim запаздывает); None — не оценить.

    Сдвиг k отсчётов: corr(k) = Σ real'[i] · sim'[i+k] (ряды центрированы
    на перекрывающемся участке), берётся argmax по k в ±lag_max_s.
    Точность — шаг дискретизации dt_s (пары отсчётов считаются равномерными).
    """
    n = len(real)
    if n < _MIN_LAG_POINTS:
        return None
    r_mean = sum(real) / n
    s_mean = sum(sim) / n
    r = [v - r_mean for v in real]
    s = [v - s_mean for v in sim]
    if sum(v * v for v in r) <= 0.0 or sum(v * v for v in s) <= 0.0:
        return None  # один из рядов постоянный — корреляция не определена
    k_max = min(int(lag_max_s / dt_s), n - 2)
    best_k, best_corr = 0, -2.0
    for k in range(-k_max, k_max + 1):
        lo, hi = max(0, -k), min(n, n - k)
        if hi - lo < _MIN_LAG_POINTS:
            continue
        a = [r[i] - sum(r[lo:hi]) / (hi - lo) for i in range(lo, hi)]
        b = [s[i + k] - sum(s[lo + k:hi + k]) / (hi - lo)
             for i in range(lo, hi)]
        den = math.sqrt(sum(v * v for v in a) * sum(v * v for v in b))
        if den <= 0.0:
            continue
        corr = sum(x * y for x, y in zip(a, b)) / den
        if corr > best_corr:
            best_corr, best_k = corr, k
    return best_k * dt_s


def compare_logs(sim: HilLog, real: HilLog, t_shift_s: float = 0.0,
                 lag_max_s: float = 2.0) -> ComparisonReport:
    """Сверка sim vs real: метрики по общим сигналам, отчёт ComparisonReport."""
    sim_t = [(t - sim.t_us()[0]) / 1e6 + t_shift_s for t in sim.t_us()] \
        if len(sim) else []
    real_t = [(t - real.t_us()[0]) / 1e6 for t in real.t_us()] \
        if len(real) else []
    if not sim_t or not real_t:
        raise CompareError("логи должны содержать хотя бы по одному отсчёту")
    lo = max(sim_t[0], real_t[0])
    hi = min(sim_t[-1], real_t[-1])
    if hi < lo:
        raise CompareError("логи не перекрываются по времени "
                           "(учтите t_shift_s)")
    overlap_s = hi - lo

    sim_cols = [c for c in sim.columns if c != "t_us"]
    real_cols = [c for c in real.columns if c != "t_us"]
    common = [c for c in sim_cols if c in real_cols]
    report = ComparisonReport(
        sim_rows=len(sim), real_rows=len(real),
        sim_span_s=sim.span_s(), real_span_s=real.span_s(),
        overlap_s=overlap_s, t_shift_s=t_shift_s,
        sim_only=tuple(c for c in sim_cols if c not in real_cols),
        real_only=tuple(c for c in real_cols if c not in sim_cols))

    real_t_us = real.t_us()
    empty: list[str] = []
    for name in common:
        sim_v = sim.values(name)
        real_v = real.values(name)
        nearest = name in NEAREST_COLUMNS
        angular = name.endswith("_rad")
        pairs: list[tuple[float, float]] = []  # (sim, real)
        paired_t_us: list[int] = []  # метки времени real (исходные, мкс)
        for tr, rv, tu in zip(real_t, real_v, real_t_us):
            if rv is None or not (lo <= tr <= hi):
                continue
            sv = _interp(sim_t, sim_v, tr, nearest)
            if sv is None:
                continue
            pairs.append((sv, float(rv)))
            paired_t_us.append(tu)

        stats = SignalStats(name=name, n=len(pairs))
        if pairs:
            diffs = [(s - r) if not angular else _wrap_pi(s - r)
                     for s, r in pairs]
            n = len(diffs)
            stats.rms = math.sqrt(sum(d * d for d in diffs) / n)
            stats.bias = sum(diffs) / n
            worst = max(range(n), key=lambda i: abs(diffs[i]))
            stats.max_abs = abs(diffs[worst])
            stats.max_abs_t_us = paired_t_us[worst]
            if n >= _MIN_LAG_POINTS:
                span_s = (paired_t_us[-1] - paired_t_us[0]) / 1e6
                if span_s > 0:
                    stats.lag_s = _lag_s([r for _, r in pairs],
                                         [s for s, _ in pairs],
                                         span_s / (n - 1), lag_max_s)
        else:
            empty.append(name)
        report.signals[name] = stats
    report.empty = tuple(empty)
    return report


def _unit(name: str) -> str:
    """Единица измерения по имени колонки (единицы — в именах колонок)."""
    if name.endswith("_mps"):
        return "м/с"
    if name.endswith("_m"):
        return "м"
    if name.endswith("_rad"):
        return "рад"
    if name.endswith("_us"):
        return "мкс"
    if name.startswith("thr_"):
        return "DShot"
    return ""


def format_report(rep: ComparisonReport) -> str:
    """Текстовый отчёт сверки: таблица метрик + примечания + как читать."""
    lines = [
        "HIL-сверка sim vs real (hillog v1)",
        f"  sim:  {rep.sim_rows} отсчётов, {rep.sim_span_s:.3f} с",
        f"  real: {rep.real_rows} отсчётов, {rep.real_span_s:.3f} с",
        f"  перекрытие: {rep.overlap_s:.3f} с; t_shift_s: {rep.t_shift_s:+.3f}",
        "",
    ]

    def fmt(v: float | None, unit: str, prec: str = ".4g") -> str:
        if v is None:
            return "—"
        text = format(v, prec)
        return f"{text} {unit}" if unit else text

    head = f"{'сигнал':<14}{'n':>6}{'RMS':>16}{'bias':>16}" \
           f"{'макс |Δ| (t)':>24}{'лаг':>12}"
    lines.append(head)
    for name, st in rep.signals.items():
        unit = _unit(name)
        if st.n == 0:
            lines.append(f"{name:<14}{0:>6}{'—':>16}{'—':>16}{'—':>24}{'—':>12}")
            continue
        when = format(st.max_abs_t_us / 1e6, ".3f") + " с"
        worst = f"{fmt(st.max_abs, unit)} ({when})"
        lag = "—" if st.lag_s is None else f"{st.lag_s:+.3f} с"
        lines.append(
            f"{name:<14}{st.n:>6}{fmt(st.rms, unit):>16}{fmt(st.bias, unit):>16}"
            f"{worst:>24}{lag:>12}")

    notes = []
    if rep.sim_only:
        notes.append("только в sim (не сравнивались): "
                     + ", ".join(rep.sim_only))
    if rep.real_only:
        notes.append("только в real (не сравнивались): "
                     + ", ".join(rep.real_only))
    if rep.empty:
        notes.append("нет парных отсчётов (сравнение невозможно): "
                     + ", ".join(rep.empty))
    if notes:
        lines += ["", "Примечания:"] + [f"  - {n}" for n in notes]

    lines += [
        "",
        "Как читать: RMS — среднеквадратичное расхождение sim − real;",
        "  bias — среднее смещение (знак: sim выше/больше real);",
        "  макс |Δ| — худший отсчёт (время — по логу real);",
        "  лаг — сдвиг по взаимной корреляции: > 0 — sim запаздывает,",
        "  < 0 — sim опережает real; точность — шаг дискретизации.",
    ]
    return "\n".join(lines) + "\n"
