"""Тесты provision: NVS-метод (с фейковым esptool) и HTTP-метод."""

import _ctx  # noqa: F401
import unittest
from unittest import mock

import db_params
import httpapi
import nvs_image
import provision

VALID_SECRET = "Ys3QQOKCbzfUE5g6GMIn-5VKoQFLE1dHW-ng2xrU9ts"


class FakeEsptool:
    """esptool-заглушка: write_flash запоминает образ, read_flash отдаёт его."""

    def __init__(self, corrupt_readback=False):
        self.written = None
        self.corrupt = corrupt_readback

    def write_flash(self, port, options, images, files, extra=None):
        class R:
            ok = True
            output = ""
        self.written = files[0].read_bytes()
        return R()

    def read_flash(self, port, addr, size, out_path):
        class R:
            ok = True
            output = ""
        data = self.written
        if self.corrupt:
            data = bytearray(data)
            data[64 + 24] ^= 0xFF  # портим значение namespace-записи
            data = bytes(data)
        out_path.write_bytes(data)
        return R()


class TestProvisionNvs(unittest.TestCase):
    def test_write_and_verify(self):
        fake = FakeEsptool()
        settings = db_params.fleet_defaults(VALID_SECRET)
        result = provision.provision_nvs("/dev/ttyACM0", settings, esptool=fake)
        self.assertTrue(result.ok)
        self.assertTrue(result.verified)
        # образ валиден и содержит наши настройки
        items = {it.key: it.value for it in nvs_image.parse_image(fake.written)}
        self.assertEqual(items["esp32_mode"], 4)
        self.assertEqual(items["baud"], 57600)
        self.assertEqual(items["espnow_secret"], VALID_SECRET)

    def test_verify_detects_mismatch(self):
        fake = FakeEsptool(corrupt_readback=True)
        settings = db_params.fleet_defaults(VALID_SECRET)
        result = provision.provision_nvs("/dev/ttyACM0", settings, esptool=fake)
        self.assertFalse(result.ok)
        self.assertFalse(result.verified)

    def test_no_verify(self):
        fake = FakeEsptool()
        result = provision.provision_nvs("/dev/ttyACM0",
                                         db_params.fleet_defaults(VALID_SECRET),
                                         esptool=fake, verify=False)
        self.assertTrue(result.ok)
        self.assertFalse(result.verified)

    def test_image_size_matches_nvs_partition(self):
        fake = FakeEsptool()
        provision.provision_nvs("/dev/ttyACM0",
                                db_params.fleet_defaults(VALID_SECRET),
                                esptool=fake, verify=False)
        self.assertEqual(len(fake.written), 0x6000)  # размер раздела nvs

    def test_write_failure(self):
        class BadFake(FakeEsptool):
            def write_flash(self, port, options, images, files, extra=None):
                class R:
                    ok = False
                    output = "no serial"
                return R()

        result = provision.provision_nvs("/dev/ttyACM0",
                                         db_params.fleet_defaults(VALID_SECRET),
                                         esptool=BadFake())
        self.assertFalse(result.ok)


class TestProvisionHttp(unittest.TestCase):
    def test_success(self):
        with mock.patch("httpapi.post_settings",
                        return_value={"status": "success",
                                      "msg": "Settings changed! Rebooting ..."}) as m:
            result = provision.provision_http("192.168.2.1",
                                              db_params.fleet_defaults(VALID_SECRET))
        self.assertTrue(result.ok)
        # в POST уходит JSON с именами NVS-ключей
        payload = m.call_args[0][1]
        self.assertEqual(payload["esp32_mode"], 4)
        self.assertEqual(payload["proto"], 4)
        self.assertEqual(payload["espnow_secret"], VALID_SECRET)

    def test_http_error(self):
        with mock.patch("httpapi.post_settings",
                        side_effect=httpapi.HttpApiError("down")):
            result = provision.provision_http("192.168.2.1",
                                              db_params.fleet_defaults(VALID_SECRET))
        self.assertFalse(result.ok)

    def test_settings_to_json_roundtrip(self):
        settings = db_params.fleet_defaults(VALID_SECRET)
        payload = db_params.settings_to_json(settings)
        self.assertEqual(set(payload), set(db_params.PARAM_SPECS))


if __name__ == "__main__":
    unittest.main()
