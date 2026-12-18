"""Тесты безопасного запуска процессов и проверки портов (safeio)."""

import _ctx  # noqa: F401
import sys
import time
import unittest
from unittest import mock

import safeio
from safeio import RunResult


class TestRun(unittest.TestCase):
    def test_ok(self):
        r = safeio.run([sys.executable, "-c", "print('hi')"], timeout=10)
        self.assertTrue(r.ok)
        self.assertEqual(r.stdout.strip(), "hi")

    def test_nonzero_exit(self):
        r = safeio.run([sys.executable, "-c", "import sys; sys.exit(3)"], timeout=10)
        self.assertFalse(r.ok)
        self.assertEqual(r.returncode, 3)

    def test_timeout_does_not_hang(self):
        """Ключевое свойство: по таймауту НЕ ждём (D-state не умирает)."""
        start = time.monotonic()
        r = safeio.run([sys.executable, "-c", "import time; time.sleep(30)"], timeout=0.5)
        self.assertLess(time.monotonic() - start, 5.0)
        self.assertTrue(r.timed_out)
        self.assertIsNone(r.returncode)
        self.assertFalse(r.ok)

    def test_missing_binary(self):
        r = safeio.run(["/no/such/binary-xyz"], timeout=5)
        self.assertFalse(r.ok)
        self.assertIn("No such file", r.error)

    def test_input_bytes(self):
        r = safeio.run([sys.executable, "-c", "import sys; sys.stdout.write(sys.stdin.read())"],
                       timeout=10, input_bytes=b"abc")
        self.assertEqual(r.stdout, "abc")


class TestProbePort(unittest.TestCase):
    def test_missing_port_is_dead_not_zombie(self):
        probe = safeio.probe_port("/dev/ttyFAKE99", timeout=10)
        self.assertFalse(probe.alive)
        self.assertFalse(probe.zombie)

    def test_timeout_marks_zombie(self):
        """Если probe завис — порт зомби, рапортуем и не открываем."""
        timed = RunResult(cmd=["x"], timed_out=True)
        with mock.patch("safeio.run", return_value=timed):
            probe = safeio.probe_port("/dev/ttyACM0", timeout=0.1)
        self.assertTrue(probe.zombie)
        self.assertFalse(probe.alive)

    def test_probe_script_isolated(self):
        """probe_port.py запускается отдельным процессом (не в текущем)."""
        import subprocess as sp
        r = sp.run([sys.executable, str(safeio.PROBE_SCRIPT)], capture_output=True,
                   text=True, timeout=10)
        self.assertNotEqual(r.returncode, 0)  # без аргументов — usage


if __name__ == "__main__":
    unittest.main()
