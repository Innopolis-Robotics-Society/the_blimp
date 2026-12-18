"""Тесты генератора/парсера NVS (nvs_image).

Golden-образ tests/fixtures/golden_settings_nvs.bin собран ОФИЦИАЛЬНЫМ
nvs_partition_gen.py (ESP-IDF) из golden_params.csv — наш генератор обязан
выдавать байт-в-байт тот же результат.
"""

import _ctx  # noqa: F401
import struct
import unittest
import zlib

import nvs_image
from _ctx import FIXTURES

GOLDEN_ITEMS = [
    ("ssid", "DroneBridge for ESP32", "string"),
    ("esp32_mode", 4, "u8"),
    ("baud", 57600, "i32"),
    ("trans_pack_size", 576, "u16"),
    ("espnow_secret", "Ys3QQOKCbzfUE5g6GMIn-5VKoQFLE1dHW-ng2xrU9ts", "string"),
]


class TestGolden(unittest.TestCase):
    """Побайтная совместимость с официальным генератором ESP-IDF."""

    def test_byte_identical_to_official_generator(self):
        golden = (FIXTURES / "golden_settings_nvs.bin").read_bytes()
        img = nvs_image.build_image(GOLDEN_ITEMS, size=0x6000)
        self.assertEqual(len(golden), 0x6000)
        self.assertEqual(img, golden)

    def test_golden_parses_back(self):
        golden = (FIXTURES / "golden_settings_nvs.bin").read_bytes()
        items = nvs_image.parse_image(golden)
        got = [(it.key, it.value, it.nvs_type) for it in items]
        want = [(k, v, e) for k, v, e in GOLDEN_ITEMS]
        self.assertEqual(got, want)
        self.assertTrue(all(it.namespace == "settings" for it in items))

    def test_golden_csv_fixture_matches(self):
        # фикстура CSV соответствует GOLDEN_ITEMS (контроль рассинхрона)
        import db_params
        rows = db_params.load_params_csv(FIXTURES / "golden_params.csv")
        self.assertEqual(rows["ssid"], "DroneBridge for ESP32")
        self.assertEqual(rows["esp32_mode"], 4)
        self.assertEqual(rows["baud"], 57600)
        self.assertEqual(rows["trans_pack_size"], 576)
        self.assertEqual(rows["espnow_secret"],
                         "Ys3QQOKCbzfUE5g6GMIn-5VKoQFLE1dHW-ng2xrU9ts")


class TestPageStructure(unittest.TestCase):
    """Структура страниц/записей по nvs_types.hpp."""

    def test_header_layout(self):
        img = nvs_image.build_image([("a", 1, "u8")], size=0x3000)
        # страница 0: state FULL (есть страница после), seq=0, version 0xFE
        state = struct.unpack("<I", img[0:4])[0]
        self.assertEqual(state, nvs_image.STATE_FULL)
        self.assertEqual(struct.unpack("<I", img[4:8])[0], 0)
        self.assertEqual(img[8], nvs_image.NVS_VERSION)
        crc = struct.unpack("<I", img[28:32])[0]
        self.assertEqual(crc, zlib.crc32(img[4:28], 0xFFFFFFFF) & 0xFFFFFFFF)
        # последняя страница — стёртая
        self.assertEqual(img[-4096:], b"\xff" * 4096)

    def test_namespace_entry(self):
        img = nvs_image.build_image([("a", 1, "u8")], size=0x3000)
        ent = img[64:96]
        self.assertEqual(ent[0], 0)            # ns_index = 0
        self.assertEqual(ent[1], nvs_image.TYPE_U8)
        self.assertEqual(ent[2], 1)            # span
        self.assertEqual(ent[8:24].split(b"\x00")[0], b"settings")
        self.assertEqual(ent[24], 1)           # значение = индекс ns (1)

    def test_string_entry_span_and_len(self):
        img = nvs_image.build_image([("s", "abc", "string")], size=0x3000)
        ent = img[96:128]  # после namespace-записи
        self.assertEqual(ent[1], nvs_image.TYPE_SZ)
        self.assertEqual(ent[2], 2)  # 1 заголовок + 1 слот данных (4 байта <= 32)
        self.assertEqual(struct.unpack("<H", ent[24:26])[0], 4)  # 'abc\0'
        data = img[128:132]
        self.assertEqual(data, b"abc\x00")

    def test_string_longer_than_one_slot(self):
        value = "x" * 100
        img = nvs_image.build_image([("s", value, "string")], size=0x3000)
        parsed = nvs_image.parse_image(img)
        self.assertEqual(parsed[0].value, value)
        ent = img[96:128]
        self.assertEqual(ent[2], 5)  # 1 + ceil(101/32) = 1 + 4


class TestRoundTrip(unittest.TestCase):
    def test_all_types(self):
        items = [
            ("u8k", 255, "u8"), ("i8k", -128, "i8"),
            ("u16k", 65535, "u16"), ("i16k", -32768, "i16"),
            ("u32k", 4294967295, "u32"), ("i32k", -2147483648, "i32"),
            ("u64k", 2 ** 64 - 1, "u64"), ("i64k", -(2 ** 63), "i64"),
            ("sk", "привет, мир!", "string"), ("empty", "", "string"),
        ]
        img = nvs_image.build_image(items, size=0x6000)
        got = {it.key: it.value for it in nvs_image.parse_image(img)}
        for k, v, _e in items:
            self.assertEqual(got[k], v, k)

    def test_many_items_multi_page(self):
        items = [(f"key{i}", f"value-{i}", "string") for i in range(200)]
        img = nvs_image.build_image(items, size=0x10000)
        parsed = nvs_image.parse_image(img)
        self.assertEqual(len(parsed), 200)
        self.assertEqual([it.key for it in parsed],
                         [f"key{i}" for i in range(200)])
        self.assertEqual([it.value for it in parsed],
                         [f"value-{i}" for i in range(200)])

    def test_items_cross_page_boundary(self):
        # строка на 3 слота + примитивы — гарантированно пересекает границу
        items = [(f"k{i}", "y" * 90, "string") for i in range(30)]
        img = nvs_image.build_image(items, size=0x8000)
        parsed = nvs_image.parse_image(img)
        self.assertEqual(len(parsed), 30)
        self.assertEqual(parsed[29].value, "y" * 90)


class TestErrors(unittest.TestCase):
    def test_parse_detects_corrupt_entry_crc(self):
        img = bytearray(nvs_image.build_image([("a", 7, "u8")], size=0x3000))
        img[96 + 24] ^= 0xFF  # портим значение записи данных (не пересчитывая crc)
        with self.assertRaises(nvs_image.NvsError):
            nvs_image.parse_image(bytes(img))
        # а с verify=False парсится (без проверки)
        items = nvs_image.parse_image(bytes(img), verify=False)
        self.assertEqual(items[0].value, 7 ^ 0xFF)

    def test_parse_detects_corrupt_string_crc(self):
        img = bytearray(nvs_image.build_image([("s", "abc", "string")], size=0x3000))
        img[128] ^= 0xFF  # портим байт строки
        with self.assertRaises(nvs_image.NvsError):
            nvs_image.parse_image(bytes(img))

    def test_size_must_be_page_multiple(self):
        with self.assertRaises(nvs_image.NvsError):
            nvs_image.build_image([], size=1000)

    def test_too_much_data(self):
        items = [(f"k{i}", "v" * 200, "string") for i in range(100)]
        with self.assertRaises(nvs_image.NvsError):
            nvs_image.build_image(items, size=0x3000)

    def test_bad_encoding(self):
        with self.assertRaises(nvs_image.NvsError):
            nvs_image.build_image([("a", 1, "float")], size=0x3000)

    def test_value_out_of_type_range(self):
        with self.assertRaises(nvs_image.NvsError):
            nvs_image.build_image([("a", 300, "u8")], size=0x3000)


if __name__ == "__main__":
    unittest.main()
