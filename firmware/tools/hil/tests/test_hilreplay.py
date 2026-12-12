"""Тесты replay: прогон лога через то же ядро/сим (manual_loop + physics).

Движок hil_replay собирается из исходников ядра/сима один раз на сессию
тестов (кэш во временном каталоге). Нет компилятора C++ — тесты replay
пропускаются (EngineNotFoundError -> SkipTest).
"""

import tempfile
import unittest
from pathlib import Path

from tools.hil import replay as replay_mod
from tools.hil.hillog import KNOWN_COLUMNS, HilLog, load

from . import EXAMPLES, FIXTURES

_ENGINE: str | None = None


def engine() -> str:
    """Движок replay (сборка кэшируется на всю сессию тестов)."""
    global _ENGINE
    if _ENGINE is None:
        path = replay_mod.build_engine(
            cache_dir=Path(tempfile.gettempdir()) / "blimp_hil_tests")
        _ENGINE = str(path)
    return _ENGINE


def rc_log(rows):
    return HilLog(KNOWN_COLUMNS, rows)


def rc_rows(t_end_s=1.0, rate_hz=10.0, arm_us=1000, forward=-1.0, yaw=0.0):
    """RC-программа: шаг t_us/rate до t_end_s включительно."""
    n = int(round(t_end_s * rate_hz)) + 1
    return [{"t_us": int(i * 1e6 / rate_hz),
             "rc_roll": 0.0, "rc_pitch": 0.0, "rc_forward": forward,
             "rc_yaw": yaw, "rc_arm_us": arm_us}
            for i in range(n)]


class TestBuild(unittest.TestCase):
    def test_missing_compiler_raises(self):
        from unittest import mock
        with mock.patch.object(replay_mod, "find_compiler",
                               return_value="/nonexistent/c++"):
            with self.assertRaises(replay_mod.EngineNotFoundError):
                replay_mod.build_engine(
                    cache_dir=Path(tempfile.gettempdir()) / "blimp_hil_x",
                    force=True)

    def test_missing_engine_binary_raises(self):
        with self.assertRaisesRegex(replay_mod.ReplayError, "не найден"):
            replay_mod.run_engine("/nonexistent/hil_replay",
                                  [(0, 0.0, 0.0, -1.0, 0.0, 1000.0)])


class TestReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            cls.engine_path = engine()
        except replay_mod.EngineNotFoundError as e:
            raise unittest.SkipTest(f"replay недоступен: {e}")

    def test_build_engine(self):
        path = Path(self.engine_path)
        self.assertTrue(path.exists())
        self.assertEqual(path.name, "hil_replay")

    def test_rebuild_cached(self):
        path = Path(self.engine_path)
        again = replay_mod.build_engine(cache_dir=path.parent)
        self.assertEqual(again, path)

    def replay(self, rows, **kw):
        return replay_mod.replay_log(rc_log(rows), engine=self.engine_path,
                                     **kw)

    def test_output_has_full_column_set_and_timeline(self):
        rows = rc_rows()
        out = self.replay(rows)
        self.assertEqual(out.columns, KNOWN_COLUMNS)
        self.assertEqual(out.t_us(), [r["t_us"] for r in rows])

    def test_disarmed_keeps_blimp_at_rest(self):
        out = self.replay(rc_rows(arm_us=1000, forward=1.0))
        for r in out.rows:
            self.assertEqual(r["armed"], 0)
            self.assertEqual(r["thr_m0"], 0)
            self.assertEqual(r["thr_m3"], 0)
            self.assertAlmostEqual(r["pos_x_m"], 0.0)
            self.assertAlmostEqual(r["vel_x_mps"], 0.0)

    def test_armed_with_forward_throttle_flies_forward(self):
        # стик газа вверх + арминг -> тяга и полёт вперёд (рост pos_x/vel_x)
        out = self.replay(rc_rows(t_end_s=3.0, arm_us=1800, forward=1.0))
        last = out.rows[-1]
        self.assertEqual(last["armed"], 1)
        self.assertGreater(last["thr_m0"], 0)
        self.assertGreater(last["pos_x_m"], 0.5)
        self.assertGreater(last["vel_x_mps"], 0.0)

    def test_rc_echo_matches_input(self):
        rows = rc_rows(yaw=0.25)
        out = self.replay(rows)
        for src, dst in zip(rows, out.rows):
            for name in ("rc_roll", "rc_pitch", "rc_forward", "rc_yaw",
                         "rc_arm_us"):
                self.assertEqual(dst[name], src[name])

    def test_missing_rc_columns_use_defaults(self):
        rows = [{"t_us": 0}, {"t_us": 100000}, {"t_us": 200000}]
        out = self.replay(rows)
        self.assertEqual(out.rows[0]["rc_forward"], -1.0)  # как у blimp_sim
        self.assertEqual(out.rows[0]["rc_arm_us"], 1000.0)
        self.assertEqual(out.rows[0]["armed"], 0)

    def test_deterministic_bitwise(self):
        rows = rc_rows(t_end_s=2.0, arm_us=1800, forward=0.7, yaw=0.1)
        out1 = self.replay(rows)
        out2 = self.replay(rows)
        self.assertEqual(out1.rows, out2.rows)

    def test_max_dt_substepping_consistent(self):
        # дробление интервала: малые шаги согласованы между собой (0.005 vs
        # 0.0025 — практически совпадают), грубый шаг лишь даёт движение
        rows = rc_rows(t_end_s=2.0, rate_hz=2.0, arm_us=1800, forward=1.0)
        fine = self.replay(rows, max_dt_s=0.005)
        finer = self.replay(rows, max_dt_s=0.0025)
        coarse = self.replay(rows, max_dt_s=0.25)
        self.assertGreater(fine.rows[-1]["pos_x_m"], 0.0)
        self.assertGreater(coarse.rows[-1]["pos_x_m"], 0.0)
        self.assertAlmostEqual(coarse.rows[-1]["pos_x_m"],
                               fine.rows[-1]["pos_x_m"], delta=0.5)
        self.assertAlmostEqual(fine.rows[-1]["pos_x_m"],
                               finer.rows[-1]["pos_x_m"], delta=0.01)

    def test_replay_of_fixture_and_example(self):
        for path in (FIXTURES / "stand_synth.csv",
                     EXAMPLES / "synth_stand_v1.csv"):
            with self.subTest(log=path.name):
                out = replay_mod.replay_log(load(path),
                                            engine=self.engine_path)
                self.assertEqual(len(out), len(load(path)))
                self.assertEqual(out.t_us(), load(path).t_us())


if __name__ == "__main__":
    unittest.main()
