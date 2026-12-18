"""Тесты обёртки esptool (esptool_client): парсинг вывода и flash_args."""

import _ctx  # noqa: F401
import tempfile
import unittest
from pathlib import Path

from esptool_client import (ChipInfo, EsptoolError, find_release_dir,
                            parse_chip_output, parse_flash_args,
                            resolve_image_file)

# реальный текст flash_args.txt из релиза (esp32s3)
FLASH_ARGS_S3 = """--flash_mode dio --flash_freq 80m --flash_size 2MB
0x0 bootloader/bootloader.bin
0x10000 db_esp32.bin
0x8000 partition_table/partition-table.bin
0x190000 www.bin
"""

ESPTOOL_CHIPID_OUT = """esptool v5.7.0
Serial port /dev/ttyACM0
Connecting...
Detecting chip type... ESP32-S3
Chip is ESP32-S3 (revision v0.2)
Features: WiFi, BLE
Crystal is 40MHz
MAC: aa:bb:cc:dd:ee:ff
Chip ID: 0x00ddeeff
"""


class TestParseChipOutput(unittest.TestCase):
    def test_full_output(self):
        info = parse_chip_output(ESPTOOL_CHIPID_OUT)
        self.assertEqual(info.chip, "esp32s3")
        self.assertEqual(info.chip_pretty, "ESP32-S3")
        self.assertEqual(info.chip_id, "0x00ddeeff")
        self.assertEqual(info.mac, "aa:bb:cc:dd:ee:ff")

    def test_variants(self):
        self.assertEqual(parse_chip_output("Chip is ESP32-C3 (revision v0.4)").chip, "esp32c3")
        self.assertEqual(parse_chip_output("Chip is ESP32 (revision v1).").chip, "esp32")
        self.assertEqual(parse_chip_output("Detecting chip type... ESP32-C6").chip, "esp32c6")
        self.assertEqual(parse_chip_output("MAC: 11:22:33:44:55:66").mac,
                         "11:22:33:44:55:66")

    def test_empty(self):
        info = parse_chip_output("")
        self.assertEqual(info.chip, "")
        self.assertEqual(info.mac, "")


class TestFlashArgs(unittest.TestCase):
    def test_parse_real_release_file(self):
        options, images = parse_flash_args(FLASH_ARGS_S3)
        self.assertEqual(options, ["--flash_mode", "dio", "--flash_freq", "80m",
                                   "--flash_size", "2MB"])
        addrs = {img.path: img.addr for img in images}
        self.assertEqual(addrs, {
            "bootloader/bootloader.bin": 0x0,
            "db_esp32.bin": 0x10000,
            "partition_table/partition-table.bin": 0x8000,
            "www.bin": 0x190000,
        })

    def test_no_addresses_raises(self):
        with self.assertRaises(EsptoolError):
            parse_flash_args("--flash_mode dio\n")

    def test_resolve_flat_and_nested(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            (d / "bootloader.bin").write_bytes(b"x")
            # в zip релиза файл плоский, а flash_args ссылается на подкаталог
            self.assertEqual(resolve_image_file(d, "bootloader/bootloader.bin"),
                             d / "bootloader.bin")
            (d / "sub").mkdir()
            (d / "sub" / "part.bin").write_bytes(b"x")
            self.assertEqual(resolve_image_file(d, "sub/part.bin"),
                             d / "sub" / "part.bin")
            with self.assertRaises(EsptoolError):
                resolve_image_file(d, "missing.bin")


class TestReleaseDir(unittest.TestCase):
    def test_unknown_variant_lists_available(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            (root / "DroneBridge_ESP32_v2_4_1_stable" / "esp32s3").mkdir(parents=True)
            d = find_release_dir("esp32s3", root=root, download=False)
            self.assertTrue(d.name == "esp32s3")
            with self.assertRaises(EsptoolError) as ctx:
                find_release_dir("esp32h2", root=root, download=False)
            self.assertIn("esp32s3", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
