"""Тесты спецификации настроек DroneBridge (db_params)."""

import _ctx  # noqa: F401
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import db_params
from _ctx import FIXTURES

VALID_SECRET = "Ys3QQOKCbzfUE5g6GMIn-5VKoQFLE1dHW-ng2xrU9ts"


class TestParamTable(unittest.TestCase):
    def test_27_params_as_in_firmware(self):
        # DB_PARAM_TOTAL_NUM = 27 (main/db_parameters.h v2.4.1)
        self.assertEqual(len(db_params.PARAM_SPECS), 27)

    def test_release_csv_keys_are_known(self):
        # все ключи из db_params.csv релиза известны таблице
        rows = db_params.load_params_csv(FIXTURES / "db_params_release.csv")
        self.assertGreaterEqual(len(rows), 22)
        for key in rows:
            self.assertIn(key, db_params.PARAM_SPECS)

    def test_espnow_secret_key(self):
        # секрет хранится в NVS-ключе espnow_secret (main/db_parameters.c:
        # db_param_init_str_param("espnow_secret", "SYS_ESPNOWPASS", "", 0, 44))
        spec = db_params.PARAM_SPECS["espnow_secret"]
        self.assertEqual(spec.mav_name, "SYS_ESPNOWPASS")
        self.assertEqual(spec.max, 43)


class TestParseValue(unittest.TestCase):
    def test_mode_by_name_and_number(self):
        self.assertEqual(db_params.parse_value("esp32_mode", "espnow_air"), 4)
        self.assertEqual(db_params.parse_value("esp32_mode", "espnow_gnd"), 5)
        self.assertEqual(db_params.parse_value("esp32_mode", "4"), 4)
        self.assertEqual(db_params.parse_value("proto", "mavlink"), 4)
        self.assertEqual(db_params.parse_value("proto", "transparent"), 5)
        self.assertEqual(db_params.parse_value("baud", "115200"), 115200)
        self.assertEqual(db_params.parse_value("wifi_en_gn", "1"), 1)

    def test_enum_values_match_firmware(self):
        # цитата: DB_WIFI_MODE_AP=1 ... ESPNOW_AIR=4, ESPNOW_GND=5, BLE=6
        self.assertEqual(db_params.ESP32_MODES,
                         {"ap": 1, "sta": 2, "ap_lr": 3, "espnow_air": 4,
                          "espnow_gnd": 5, "ble": 6})
        # DB_SERIAL_PROTOCOL_MSPLTM=1, MAVLINK=4, TRANSPARENT=5
        self.assertEqual(db_params.SERIAL_PROTOS,
                         {"mspltm": 1, "mavlink": 4, "transparent": 5})

    def test_bad_values(self):
        for key, raw in [("esp32_mode", "wifi"), ("esp32_mode", "9"),
                         ("proto", "0"), ("baud", "fast"), ("baud", "100"),
                         ("wifi_chan", "14"), ("no_such_key", "1")]:
            with self.assertRaises(db_params.ParamError, msg=f"{key}={raw}"):
                db_params.parse_value(key, raw)

    def test_string_length_limits(self):
        db_params.validate("ssid", "x" * 32)
        with self.assertRaises(db_params.ParamError):
            db_params.validate("ssid", "x" * 33)
        db_params.validate("wifi_pass", "1234567")
        with self.assertRaises(db_params.ParamError):
            db_params.validate("wifi_pass", "123456")

    def test_parse_kv(self):
        got = db_params.parse_kv(["esp32_mode=espnow_air", "baud=57600"])
        self.assertEqual(got, {"esp32_mode": 4, "baud": 57600})
        with self.assertRaises(db_params.ParamError):
            db_params.parse_kv(["baud"])


class TestCsv(unittest.TestCase):
    def test_load_release_format(self):
        rows = db_params.load_params_csv(FIXTURES / "db_params_release.csv")
        # значения из реального db_params.csv релиза v2.4.1
        self.assertEqual(rows["esp32_mode"], 1)          # AP в дефолтах релиза
        self.assertEqual(rows["proto"], 4)               # MAVLink
        self.assertEqual(rows["baud"], 57600)
        self.assertEqual(rows["ssid"], "DroneBridge for ESP32")
        self.assertEqual(rows["wifi_pass"], "dronebridge")

    def test_bad_csv(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "bad.csv"
            p.write_text("key,type,encoding,value\nfoo,data,u8,1\n")
            with self.assertRaises(db_params.ParamError):
                db_params.load_params_csv(p)
            p.write_text("key,type,encoding,value\nssid,string,x\n")
            with self.assertRaises(db_params.ParamError):
                db_params.load_params_csv(p)


class TestSecret(unittest.TestCase):
    def test_load_secret_default_file(self):
        # DEFAULT_SECRET_FILE (tools/logs/espnow-secret.txt) в git не входит и в CI
        # отсутствует — подменяем путь на временный файл того же формата.
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "espnow-secret.txt"
            p.write_text(VALID_SECRET + "\n")
            with mock.patch.object(db_params, "DEFAULT_SECRET_FILE", p):
                secret = db_params.load_secret()
        self.assertEqual(secret, VALID_SECRET)

    def test_bad_secret(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "secret.txt"
            p.write_text("short\n")
            with self.assertRaises(db_params.ParamError):
                db_params.load_secret(p)
            p.write_text("x" * 43 + "\n")  # валидно
            self.assertEqual(db_params.load_secret(p), "x" * 43)
            p.write_text("+" * 43)  # '+' не из Base64URL алфавита
            with self.assertRaises(db_params.ParamError):
                db_params.load_secret(p)

    def test_secret_alphabet_matches_firmware(self):
        # db_espnow_binding.c: alphabet = [A-Za-z0-9-_], 43 символа
        self.assertTrue(db_params._SECRET_RE.match(VALID_SECRET))


class TestFleetDefaults(unittest.TestCase):
    def test_defaults(self):
        settings = db_params.fleet_defaults(VALID_SECRET)
        self.assertEqual(settings["esp32_mode"], 4)   # ESP-NOW
        self.assertEqual(settings["proto"], 4)        # MAVLink
        self.assertEqual(settings["baud"], 57600)
        self.assertEqual(settings["espnow_secret"], VALID_SECRET)

    def test_items_for_nvs(self):
        settings = db_params.fleet_defaults(VALID_SECRET)
        items = db_params.items_for_nvs(settings)
        self.assertEqual(len(items), 27)
        by_key = {k: (v, e) for k, v, e in items}
        self.assertEqual(by_key["baud"], (57600, "i32"))
        self.assertEqual(by_key["espnow_secret"], (VALID_SECRET, "string"))

    def test_redact(self):
        shown = db_params.redact({"wifi_pass": "dronebridge", "baud": 57600})
        self.assertNotIn("dronebridge", str(shown))
        self.assertEqual(shown["baud"], 57600)


if __name__ == "__main__":
    unittest.main()
