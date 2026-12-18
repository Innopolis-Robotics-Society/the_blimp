"""Смоук-тесты CLI: --help подкоманд, validate/compare/replay на фикстурах."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from tools.hil import cli
from tools.hil import replay as replay_mod
from tools.hil.hillog import load

from . import EXAMPLES, FIXTURES, HIL_DIR

SUBCOMMANDS = ["record", "validate", "replay", "compare"]


class TestHelpSmoke(unittest.TestCase):
    """python3 tools/hil ... --help работает для каждой подкоманды."""

    def _run(self, *args):
        return subprocess.run([sys.executable, str(HIL_DIR), *args],
                              capture_output=True, text=True, timeout=60)

    def test_top_help(self):
        r = self._run("--help")
        self.assertEqual(r.returncode, 0)
        for name in SUBCOMMANDS:
            self.assertIn(name, r.stdout)

    def test_each_subcommand_help(self):
        for name in SUBCOMMANDS:
            with self.subTest(cmd=name):
                r = self._run(name, "--help")
                self.assertEqual(r.returncode, 0, r.stderr)
                self.assertIn("usage", r.stdout)

    def test_unknown_command_fails(self):
        r = self._run("frobnicate")
        self.assertEqual(r.returncode, 2)

    def test_replay_help_mentions_max_dt(self):
        r = self._run("replay", "--help")
        self.assertIn("--max-dt", r.stdout)

    def test_compare_help_mentions_t_shift(self):
        r = self._run("compare", "--help")
        self.assertIn("--t-shift-s", r.stdout)


class TestValidate(unittest.TestCase):
    def test_validate_ok(self):
        self.assertEqual(cli.main(["validate", str(FIXTURES / "stand_synth.csv")]), 0)

    def test_validate_example(self):
        self.assertEqual(
            cli.main(["validate", str(EXAMPLES / "synth_stand_v1.csv")]), 0)

    def test_validate_bad(self):
        self.assertEqual(
            cli.main(["validate", str(FIXTURES / "bad_no_marker.csv")]), 1)

    def test_validate_missing_file(self):
        self.assertEqual(cli.main(["validate", "/nonexistent/log.csv"]), 1)


class TestCompare(unittest.TestCase):
    def test_compare_self(self):
        with tempfile.TemporaryDirectory() as d:
            report = Path(d) / "report.txt"
            rc = cli.main(["compare", str(FIXTURES / "stand_synth.csv"),
                           str(FIXTURES / "stand_synth.csv"),
                           "-o", str(report)])
            self.assertEqual(rc, 0)
            text = report.read_text(encoding="utf-8")
            self.assertIn("HIL-сверка sim vs real", text)
            self.assertIn("pos_x_m", text)

    def test_compare_no_overlap_fails(self):
        self.assertEqual(
            cli.main(["compare", str(FIXTURES / "stand_synth.csv"),
                      str(FIXTURES / "stand_synth.csv"),
                      "--t-shift-s", "100"]), 1)


class TestReplayCommand(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            cls.engine = replay_mod.build_engine(
                cache_dir=Path(tempfile.gettempdir()) / "blimp_hil_tests")
        except replay_mod.EngineNotFoundError as e:
            raise unittest.SkipTest(f"replay недоступен: {e}")

    def test_replay_writes_output(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / "out.csv"
            rc = cli.main(["replay", str(FIXTURES / "stand_synth.csv"),
                           "-o", str(out), "--engine", str(self.engine)])
            self.assertEqual(rc, 0)
            log = load(out)
            self.assertEqual(len(log), len(load(FIXTURES / "stand_synth.csv")))
            self.assertIn("thr_m0", log.columns)

    def test_replay_default_output_name(self):
        # выход рядом с входом: *.replay.csv (во временном каталоге)
        with tempfile.TemporaryDirectory() as d:
            src = Path(d) / "in.csv"
            src.write_bytes((FIXTURES / "stand_synth.csv").read_bytes())
            out = src.with_suffix(".replay.csv")
            rc = cli.main(["replay", str(src), "--engine", str(self.engine)])
            self.assertEqual(rc, 0)
            self.assertTrue(out.exists())


if __name__ == "__main__":
    unittest.main()
