"""Тесты сравнения логов sim vs real: метрики, лаг, интерполяция, отчёт."""

import math
import unittest

from tools.hil.compare import CompareError, compare_logs, format_report
from tools.hil.hillog import HilLog


def make_log(rows, columns=("t_us", "pos_x_m", "yaw_rad", "armed")):
    return HilLog(columns, rows)


def pulse_rows(t_end_s=4.0, rate_hz=50.0, delay_s=0.0):
    """Два гауссовых импульса (t=1.0 с и 2.5 с) со сдвигом delay_s.

    Непериодический сигнал — лаг по взаимной корреляции определён
    однозначно (на чистом синусе лаг неоднозначен по модулю периода).
    """
    n = int(round(t_end_s * rate_hz)) + 1
    rows = []
    for i in range(n):
        t = i / rate_hz
        v = (math.exp(-((t - 1.0 - delay_s) / 0.25) ** 2)
             + 0.5 * math.exp(-((t - 2.5 - delay_s) / 0.4) ** 2))
        rows.append({"t_us": int(round(t * 1e6)), "pos_x_m": v})
    return rows


class TestIdentical(unittest.TestCase):
    def test_self_compare_is_zero(self):
        log = make_log(pulse_rows())
        rep = compare_logs(log, log)
        st = rep.signals["pos_x_m"]
        self.assertEqual(st.n, len(log))
        self.assertAlmostEqual(st.rms, 0.0)
        self.assertAlmostEqual(st.bias, 0.0)
        self.assertAlmostEqual(st.max_abs, 0.0)
        self.assertAlmostEqual(st.lag_s, 0.0)

    def test_constant_offset(self):
        real = make_log(pulse_rows())
        sim = make_log([{"t_us": r["t_us"], "pos_x_m": r["pos_x_m"] + 0.25}
                        for r in pulse_rows()])
        st = compare_logs(sim, real).signals["pos_x_m"]
        self.assertAlmostEqual(st.bias, 0.25, places=6)
        self.assertAlmostEqual(st.rms, 0.25, places=6)
        self.assertAlmostEqual(st.max_abs, 0.25, places=6)


class TestLag(unittest.TestCase):
    def test_sim_trailing_reports_positive_lag(self):
        # real опережает sim на 0.2 с: sim запаздывает -> лаг > 0.
        real = make_log(pulse_rows())
        sim = make_log(pulse_rows(delay_s=0.2))
        st = compare_logs(sim, real).signals["pos_x_m"]
        self.assertIsNotNone(st.lag_s)
        self.assertGreater(st.lag_s, 0.15)
        self.assertLess(st.lag_s, 0.25)

    def test_sim_leading_reports_negative_lag(self):
        real = make_log(pulse_rows(delay_s=0.2))
        sim = make_log(pulse_rows())
        st = compare_logs(sim, real).signals["pos_x_m"]
        self.assertLess(st.lag_s, -0.15)

    def test_lag_max_limits_search(self):
        real = make_log(pulse_rows())
        sim = make_log(pulse_rows(delay_s=1.5))
        st = compare_logs(sim, real, lag_max_s=0.5).signals["pos_x_m"]
        self.assertLessEqual(abs(st.lag_s), 0.5 + 1e-9)

    def test_constant_series_has_no_lag(self):
        real = make_log([{"t_us": i * 100000, "pos_x_m": 1.0}
                         for i in range(20)])
        st = compare_logs(real, real).signals["pos_x_m"]
        self.assertIsNone(st.lag_s)


class TestAngles(unittest.TestCase):
    def test_yaw_wraps_around_pi(self):
        rows = [{"t_us": i * 100000, "yaw_rad": 3.1} for i in range(10)]
        sim = HilLog(["t_us", "yaw_rad"],
                     [{**r, "yaw_rad": r["yaw_rad"] + 2 * math.pi - 0.1}
                      for r in rows])
        st = compare_logs(sim, make_log(rows)).signals["yaw_rad"]
        # разница ±(2π − 0.1) по модулю 2π — это 0.1, а не ~6.2
        self.assertAlmostEqual(st.max_abs, 0.1, places=6)
        self.assertLess(st.rms, 0.11)


class TestSparseAndMissing(unittest.TestCase):
    def test_none_values_dropped(self):
        real = make_log([{"t_us": 0, "pos_x_m": 0.0},
                         {"t_us": 100000, "pos_x_m": None},
                         {"t_us": 200000, "pos_x_m": 2.0}])
        sim = make_log([{"t_us": 0, "pos_x_m": 0.0},
                        {"t_us": 100000, "pos_x_m": 1.0},
                        {"t_us": 200000, "pos_x_m": 2.0}])
        st = compare_logs(sim, real).signals["pos_x_m"]
        self.assertEqual(st.n, 2)

    def test_gap_in_sim_not_interpolated(self):
        # дыра в sim (None посреди) — пара с real внутри дыры отбрасывается
        sim = make_log([{"t_us": 0, "pos_x_m": 0.0},
                        {"t_us": 100000, "pos_x_m": None},
                        {"t_us": 200000, "pos_x_m": 2.0}])
        real = make_log([{"t_us": 0, "pos_x_m": 0.0},
                         {"t_us": 50000, "pos_x_m": 0.5},
                         {"t_us": 150000, "pos_x_m": 1.5},
                         {"t_us": 200000, "pos_x_m": 2.0}])
        st = compare_logs(sim, real).signals["pos_x_m"]
        self.assertEqual(st.n, 2)  # 0.5 и 1.5 внутри дыры — отброшены

    def test_sim_only_and_real_only_reported(self):
        sim = HilLog(["t_us", "pos_x_m", "thr_m0"],
                     [{"t_us": 0, "pos_x_m": 1.0, "thr_m0": 100}])
        real = HilLog(["t_us", "pos_x_m", "rc_yaw"],
                      [{"t_us": 0, "pos_x_m": 1.0, "rc_yaw": 0.1}])
        rep = compare_logs(sim, real)
        self.assertEqual(rep.sim_only, ("thr_m0",))
        self.assertEqual(rep.real_only, ("rc_yaw",))
        self.assertIn("pos_x_m", rep.signals)

    def test_empty_common_signal_noted(self):
        sim = make_log([{"t_us": 0, "pos_x_m": 1.0}])
        rep = compare_logs(sim, sim)
        # yaw_rad/armed в логе есть колонками, но данных нет — пар нет
        self.assertIn("yaw_rad", rep.empty)
        text = format_report(rep)
        self.assertIn("нет парных отсчётов", text)


class TestAlignment(unittest.TestCase):
    def test_interpolation_between_sim_samples(self):
        # sim на 10 Гц (линейный ряд value = 10*t), real — вдвое чаще:
        # интерполяция sim на метки real даёт те же значения
        sim = make_log([{"t_us": i * 100000, "pos_x_m": float(i)}
                        for i in range(11)])
        real = make_log([{"t_us": j * 50000, "pos_x_m": j * 0.5}
                         for j in range(21)])
        st = compare_logs(sim, real).signals["pos_x_m"]
        self.assertAlmostEqual(st.rms, 0.0, places=6)

    def test_nearest_for_armed_column(self):
        # armed 0/1: интерполяция не применяется, берётся ближайший отсчёт
        sim = HilLog(["t_us", "armed"], [
            {"t_us": 0, "armed": 0.0}, {"t_us": 100000, "armed": 1.0}])
        real = HilLog(["t_us", "armed"], [
            {"t_us": 0, "armed": 0.0},
            {"t_us": 30000, "armed": 0.0},   # ближе к sim[0]
            {"t_us": 90000, "armed": 1.0},   # ближе к sim[1]
            {"t_us": 100000, "armed": 1.0}])
        st = compare_logs(sim, real).signals["armed"]
        self.assertEqual(st.n, 4)
        self.assertAlmostEqual(st.max_abs, 0.0, places=6)

    def test_t_shift_moves_sim(self):
        # sim отстаёт на 0.5 с (значения сдвинуты во времени): без подгонки
        # расхождение большое, с t_shift_s=-0.5 ряды совпадают.
        real = make_log(pulse_rows())
        sim = make_log(pulse_rows(delay_s=0.5))
        st_raw = compare_logs(sim, real).signals["pos_x_m"]
        self.assertGreater(st_raw.rms, 0.1)
        st = compare_logs(sim, real, t_shift_s=-0.5).signals["pos_x_m"]
        # линейная интерполяция импульса — погрешность порядка (dt/σ)²
        self.assertLess(st.rms, 1e-3)

    def test_no_overlap_raises(self):
        # метки нормализуются к первому отсчёту каждого лога — расхождение
        # возникает через t_shift_s
        sim = make_log([{"t_us": 0, "pos_x_m": 0.0},
                        {"t_us": 100000, "pos_x_m": 1.0}])
        real = make_log([{"t_us": 0, "pos_x_m": 0.0},
                         {"t_us": 100000, "pos_x_m": 1.0}])
        with self.assertRaisesRegex(CompareError, "перекрываются"):
            compare_logs(sim, real, t_shift_s=10.0)

    def test_empty_log_raises(self):
        sim = make_log([])
        real = make_log([{"t_us": 0, "pos_x_m": 0.0}])
        with self.assertRaises(CompareError):
            compare_logs(sim, real)


class TestReport(unittest.TestCase):
    def test_report_contains_metrics_and_notes(self):
        real = make_log(pulse_rows())
        sim = HilLog(["t_us", "pos_x_m", "yaw_rad", "armed", "extra_col"],
                     [{**r, "extra_col": 1.0} for r in pulse_rows()])
        rep = compare_logs(sim, real)
        text = format_report(rep)
        self.assertIn("HIL-сверка sim vs real", text)
        self.assertIn("pos_x_m", text)
        self.assertIn("только в sim", text)
        self.assertIn("extra_col", text)
        self.assertIn("Как читать", text)

    def test_units_in_report(self):
        rows = [{"t_us": i * 100000, "pos_x_m": float(i), "yaw_rad": 0.1 * i}
                for i in range(10)]
        log = make_log(rows)
        text = format_report(compare_logs(log, log))
        self.assertIn("м", text)   # pos_x_m -> метры
        self.assertIn("рад", text)  # yaw_rad -> радианы


if __name__ == "__main__":
    unittest.main()
