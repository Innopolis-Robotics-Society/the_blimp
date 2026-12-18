"""Смоук-тесты CLI: --help всех подкоманд, сборка настроек, cmd raw."""

import _ctx  # noqa: F401
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import cli
import db_params
from _ctx import FLEET_DIR, FIXTURES

SUBCOMMANDS = ["doctor", "discover", "flash", "ota", "reboot", "provision",
               "monitor", "link-test", "cmd"]

# Тот же валидный секрет, что в test_db_params (43 символа Base64URL).
VALID_SECRET = "Ys3QQOKCbzfUE5g6GMIn-5VKoQFLE1dHW-ng2xrU9ts"


class TestHelpSmoke(unittest.TestCase):
    """python3 tools/fleet ... --help работает для каждой подкоманды."""

    def _run(self, *args):
        return subprocess.run([sys.executable, str(FLEET_DIR), *args],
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

    def test_provision_help_mentions_key_value(self):
        r = self._run("provision", "--help")
        self.assertIn("key=value", r.stdout)
        self.assertIn("--set", r.stdout)


class TestBuildSettings(unittest.TestCase):
    def _args(self, *extra):
        return cli.build_parser().parse_args(["provision", "node1", *extra])

    @staticmethod
    def _kv(*pairs):
        out = []
        for p in pairs:
            out += ["--set", p]
        return out

    def test_defaults_with_secret(self):
        # Файл секрета по умолчанию (tools/logs/espnow-secret.txt) в git не входит
        # и в CI отсутствует — подменяем путь на временный файл того же формата.
        with tempfile.TemporaryDirectory() as td:
            secret_file = Path(td) / "espnow-secret.txt"
            secret_file.write_text(VALID_SECRET + "\n")
            with mock.patch.object(db_params, "DEFAULT_SECRET_FILE", secret_file):
                settings = cli._build_settings(self._args())
        self.assertEqual(settings["esp32_mode"], 4)
        self.assertEqual(settings["proto"], 4)
        self.assertEqual(settings["baud"], 57600)
        self.assertEqual(len(settings["espnow_secret"]), 43)

    def test_kv_overrides(self):
        settings = cli._build_settings(
            self._args("--no-secret", *self._kv("esp32_mode=espnow_gnd", "baud=115200")))
        self.assertEqual(settings["esp32_mode"], 5)
        self.assertEqual(settings["baud"], 115200)
        self.assertEqual(settings["espnow_secret"], "")  # --no-secret

    def test_params_csv(self):
        settings = cli._build_settings(
            self._args("--no-secret", "--params",
                       str(FIXTURES / "db_params_release.csv")))
        self.assertEqual(settings["ssid"], "DroneBridge for ESP32")
        self.assertEqual(settings["esp32_mode"], 1)  # из csv релиза (AP)

    def test_bad_kv_raises(self):
        with self.assertRaises(ValueError):
            cli._build_settings(self._args("--no-secret", *self._kv("baud=fast")))

    def test_missing_secret_file_raises(self):
        with self.assertRaises(ValueError):
            cli._build_settings(self._args("--secret-file", "/no/such/secret"))


class TestFlashProvisionFlag(unittest.TestCase):
    def test_flag_parses(self):
        args = cli.build_parser().parse_args(["flash", "node1", "--provision"])
        self.assertTrue(args.provision)
        args = cli.build_parser().parse_args(["flash", "node1"])
        self.assertFalse(args.provision)


class TestRemoteCommands(unittest.TestCase):
    """Парсер новых команд удалённого обслуживания (reboot/ota)."""

    def test_reboot_flags(self):
        args = cli.build_parser().parse_args(
            ["reboot", "air5", "--http", "192.168.2.1", "--no-wait"])
        self.assertEqual(args.func, cli.cmd_reboot)
        self.assertEqual(args.http, "192.168.2.1")
        self.assertFalse(args.wait)
        # по умолчанию ждём перезагрузки
        args = cli.build_parser().parse_args(["reboot", "air5"])
        self.assertTrue(args.wait)

    def test_ota_flags(self):
        args = cli.build_parser().parse_args(
            ["ota", "--all", "--fw", "/tmp/fw", "--via", "http"])
        self.assertEqual(args.func, cli.cmd_ota)
        self.assertTrue(args.all)
        self.assertEqual(args.fw, "/tmp/fw")
        self.assertEqual(args.via, "http")
        args = cli.build_parser().parse_args(["ota", "air5"])
        self.assertEqual(args.via, "auto")

    def test_flash_via_flag(self):
        args = cli.build_parser().parse_args(["flash", "--all", "--via", "serial"])
        self.assertEqual(args.via, "serial")


class TestCmdRaw(unittest.TestCase):
    def test_cmd_raw_roundtrip(self):
        class FakeSer:
            def __init__(self):
                self.written = b""

            def write(self, data):
                self.written += data

            def read(self, n):
                return b""

            def close(self):
                pass

        ser = FakeSer()
        import contextlib, io
        with mock.patch("cli._open_checked", return_value=ser), \
             contextlib.redirect_stdout(io.StringIO()):
            rc = cli.main(["cmd", "/dev/ttyACM0", "raw", "fd01", "--hex", "--wait", "0.05"])
        self.assertEqual(rc, 1)  # ответа нет
        self.assertEqual(ser.written, b"\xfd\x01")

    def test_resolve_targets_all(self):
        class Args:
            all = True
            nodes = []
            node = None
            nodes_file = None
        with mock.patch("cli.list_serial_ports", return_value=[]):
            with self.assertRaises(Exception):
                cli._resolve_targets(Args())


if __name__ == "__main__":
    unittest.main()
