"""Тесты discover: опрос узла через фейковый esptool."""

import _ctx  # noqa: F401
import unittest

import db_params
import discover
import nvs_image
from esptool_client import ChipInfo

VALID_SECRET = "Ys3QQOKCbzfUE5g6GMIn-5VKoQFLE1dHW-ng2xrU9ts"


class FakeEsptool:
    """esptool-заглушка: identify + read_flash с готовым NVS-образом."""

    def __init__(self, image: bytes, chip="esp32s3", fail_read=False):
        self.image = image
        self.chip = chip
        self.fail_read = fail_read

    def identify(self, port):
        return ChipInfo(chip=self.chip, chip_pretty="ESP32-S3",
                        chip_id="0x00ddeeff", mac="aa:bb:cc:dd:ee:ff")

    def read_flash(self, port, addr, size, out_path):
        class R:
            ok = True
            output = ""
        if self.fail_read:
            r = R()
            r.ok = False
            r.output = "flash read failed"
            return r
        out_path.write_bytes(self.image[:size] if len(self.image) >= size
                             else self.image + b"\xff" * (size - len(self.image)))
        return R()


def settings_image() -> bytes:
    settings = db_params.fleet_defaults(VALID_SECRET)
    return nvs_image.build_image(db_params.items_for_nvs(settings), size=0x6000)


class TestDiscover(unittest.TestCase):
    def test_full_discovery(self):
        fake = FakeEsptool(settings_image())
        info = discover.discover_port("/dev/ttyACM0", esptool=fake)
        self.assertEqual(info.chip.chip, "esp32s3")
        self.assertEqual(info.chip.mac, "aa:bb:cc:dd:ee:ff")
        self.assertEqual(info.settings["esp32_mode"], 4)
        self.assertEqual(info.settings["proto"], 4)
        self.assertEqual(info.settings["baud"], 57600)
        self.assertEqual(info.settings["espnow_secret"], VALID_SECRET)
        self.assertEqual(info.errors, [])

    def test_read_failure_reported(self):
        fake = FakeEsptool(b"", fail_read=True)
        info = discover.discover_port("/dev/ttyACM0", esptool=fake)
        self.assertTrue(any("nvs" in e for e in info.errors))

    def test_format_node_redacts_secret(self):
        fake = FakeEsptool(settings_image())
        info = discover.discover_port("/dev/ttyACM0", esptool=fake)
        text = discover.format_node(info)
        self.assertNotIn(VALID_SECRET, text)
        self.assertIn("esp32_mode", text)
        self.assertIn("espnow_air", text)  # enum разворачивается в имя
        self.assertIn("ESP32-S3", text)

    def test_unknown_nvs_keys_kept(self):
        # bind_role (db_espnow_binding.c) не входит в таблицу параметров
        items = [("ssid", "x", "string"), ("bind_role", 2, "u8")]
        fake = FakeEsptool(nvs_image.build_image(items, size=0x6000))
        info = discover.discover_port("/dev/ttyACM0", esptool=fake)
        self.assertEqual(info.extra_keys, {"bind_role": 2})
        self.assertIn("bind_role", discover.format_node(info))

    def test_items_to_settings(self):
        items = [nvs_image.NvsItem("settings", "baud", "i32", 57600),
                 nvs_image.NvsItem("settings", "zzz", "u8", 1)]
        settings, extra = discover._items_to_settings(items)
        self.assertEqual(settings, {"baud": 57600})
        self.assertEqual(extra, {"zzz": 1})


if __name__ == "__main__":
    unittest.main()
