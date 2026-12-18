"""Тесты формата лога стенда (hillog v1): чтение/запись, валидация, фикстуры."""

import unittest

from tools.hil import hillog
from tools.hil.hillog import HilLog, HilLogError

from . import EXAMPLES, FIXTURES

SMALL_LOG = """# hillog v1
t_us,pos_x_m,armed
0,0.5,0
100000,,1
200000,1.5,1
"""


class TestRoundtrip(unittest.TestCase):
    def _log(self):
        return HilLog(["t_us", "pos_x_m", "yaw_rad"], [
            {"t_us": 0, "pos_x_m": 0.25, "yaw_rad": None},
            {"t_us": 50000, "pos_x_m": None, "yaw_rad": -1.5},
        ])

    def test_write_read_identical_values(self):
        log = self._log()
        back = hillog.parse(hillog.dumps(log))
        self.assertEqual(back.columns, log.columns)
        self.assertEqual(back.t_us(), [0, 50000])
        self.assertEqual(back.rows, log.rows)

    def test_none_written_as_empty_cell(self):
        text = hillog.dumps(self._log())
        self.assertIn("0,0.25,\n", text)
        self.assertIn("50000,,-1.5\n", text)

    def test_marker_is_first_line(self):
        text = hillog.dumps(self._log())
        self.assertEqual(text.splitlines()[0], hillog.MARKER)

    def test_load_save_file(self):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "log.csv"
            log = self._log()
            hillog.save(path, log)
            self.assertEqual(hillog.load(path).rows, log.rows)


class TestParseErrors(unittest.TestCase):
    def test_missing_marker(self):
        with self.assertRaisesRegex(HilLogError, "маркера"):
            hillog.parse("t_us,pos_x_m\n0,1\n")

    def test_wrong_version(self):
        with self.assertRaisesRegex(HilLogError, "версия"):
            hillog.parse("# hillog v2\nt_us\n0\n")

    def test_empty_text(self):
        with self.assertRaisesRegex(HilLogError, "пустой"):
            hillog.parse("\n  \n")

    def test_t_us_must_be_first_column(self):
        with self.assertRaisesRegex(HilLogError, "первая колонка"):
            hillog.parse("# hillog v1\npos_x_m,t_us\n1,0\n")

    def test_duplicate_columns(self):
        with self.assertRaisesRegex(HilLogError, "повторяющиеся"):
            hillog.parse("# hillog v1\nt_us,t_us\n0,0\n")

    def test_wrong_cell_count(self):
        with self.assertRaisesRegex(HilLogError, "ожидалось 2"):
            hillog.parse("# hillog v1\nt_us,pos_x_m\n0,1,2\n")

    def test_non_numeric_value(self):
        with self.assertRaisesRegex(HilLogError, "не число"):
            hillog.parse("# hillog v1\nt_us,pos_x_m\n0,abc\n")

    def test_empty_t_us(self):
        with self.assertRaisesRegex(HilLogError, "t_us"):
            hillog.parse("# hillog v1\nt_us,pos_x_m\n,1\n")

    def test_non_monotonic_t_us(self):
        with self.assertRaisesRegex(HilLogError, "не растёт"):
            hillog.parse("# hillog v1\nt_us\n100\n100\n")

    def test_comments_and_blank_lines_ignored(self):
        log = hillog.parse("# hillog v1\n# колонки:\nt_us,pos_x_m\n\n0,1\n"
                           "# хвост\n100,2\n")
        self.assertEqual(len(log), 2)

    def test_constructor_validates_rows_too(self):
        with self.assertRaises(HilLogError):
            HilLog(["t_us"], [{"t_us": 5}, {"t_us": 5}])


class TestParseValues(unittest.TestCase):
    def test_sparse_cells_are_none(self):
        log = hillog.parse(SMALL_LOG)
        self.assertEqual(log.values("pos_x_m"), [0.5, None, 1.5])
        self.assertEqual(log.values("armed"), [0.0, 1.0, 1.0])
        self.assertEqual(log.columns_with_data(), ("t_us", "pos_x_m", "armed"))

    def test_unknown_columns_preserved(self):
        log = hillog.parse("# hillog v1\nt_us,custom_sig\n0,7\n")
        self.assertEqual(log.columns, ("t_us", "custom_sig"))
        self.assertEqual(log.values("custom_sig"), [7.0])

    def test_span(self):
        log = hillog.parse(SMALL_LOG)
        self.assertAlmostEqual(log.span_s(), 0.2)


class TestFixtures(unittest.TestCase):
    """Фикстуры и пример-лог в комплекте читаются и валидны."""

    def test_fixture_reads(self):
        log = hillog.load(FIXTURES / "stand_synth.csv")
        self.assertEqual(len(log), 26)
        self.assertEqual(log.columns, hillog.KNOWN_COLUMNS)
        self.assertAlmostEqual(log.span_s(), 1.0)

    def test_example_log_valid(self):
        log = hillog.load(EXAMPLES / "synth_stand_v1.csv")
        self.assertEqual(len(log), 51)
        # в примере есть и арминг, и движение — годится для демонстрации
        self.assertIn("rc_arm_us", log.columns_with_data())
        self.assertTrue(any(v == 1800.0 for v in log.values("rc_arm_us")))

    def test_bad_fixture_rejected(self):
        with self.assertRaises(HilLogError):
            hillog.load(FIXTURES / "bad_no_marker.csv")


if __name__ == "__main__":
    unittest.main()
