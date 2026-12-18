"""Тесты удалённого обслуживания узлов (remote): reboot, OTA, диспетчер транспортов.

Железа нет: поднимается HTTP-сервер-двойник узла (http.server) в двух лицах:
  * DroneBridge v2.4.1 — info/settings как в прошивке, POST /api/settings
    перезагружает узел (save-and-reboot), OTA-загрузки нет;
  * наша будущая прошивка (blimp) — capabilities [ota, reboot],
    POST /api/system/reboot и POST /api/firmware (esp_ota-загрузка).
«Перезагрузка» симулируется окном, в котором сервер закрывает соединения.
"""

import _ctx  # noqa: F401
import contextlib
import json
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest import mock

import cli
import nodes
import remote
from esptool_client import ChipInfo, FlashImage

DRONEBRIDGE_INFO = {
    "db_build_version": 23, "major_version": 2, "minor_version": 4,
    "patch_version": 1, "esp_chip_model": "ESP32-S3", "esp_mac": "aa:bb:cc:dd:ee:ff",
}
BLIMP_INFO = {
    "firmware": "blimp", "version": "0.2.0",
    "capabilities": ["ota", "reboot"],
    "esp_chip_model": "ESP32-S3", "esp_mac": "aa:bb:cc:dd:ee:ff",
}


class _Handler(BaseHTTPRequestHandler):
    """Обработчик HTTP API узла (см. httpapi.py для списка endpoints)."""

    def log_message(self, *args):  # тихо
        pass

    def _down(self) -> bool:
        """Окно «узел перезагружается»: соединение рвётся без ответа."""
        if self.server.state["down_until"] > time.monotonic():
            self.connection.close()
            return True
        return False

    def _send_json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _rebooting(self):
        self.server.state["down_until"] = time.monotonic() + self.server.state["down_s"]

    def do_GET(self):
        if self._down():
            return
        if self.path == "/api/system/info":
            self._send_json(self.server.state["info"])
        elif self.path == "/api/settings":
            self._send_json(self.server.state["settings"])
        else:
            self._send_json({"error": "not found"}, 404)

    def do_POST(self):
        if self._down():
            return
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length)
        st = self.server.state
        if self.path == "/api/settings":
            st["settings_posts"].append(json.loads(body))
            # save-and-reboot поведение DroneBridge (http_server.c)
            self._send_json({"status": "success",
                             "msg": "Settings changed! Rebooting ..."})
            self._rebooting()
        elif self.path == "/api/system/reboot" and st["has_api_reboot"]:
            st["reboot_posts"].append(body)
            self._send_json({"status": "success", "msg": "rebooting"})
            self._rebooting()
        elif self.path == "/api/firmware" and st["has_ota"]:
            st["uploads"].append(body)
            if st["fail_firmware"]:
                self._send_json({"status": "error", "msg": "flash failed"}, 500)
                return
            self._send_json({"status": "success",
                             "version": st["info"].get("version", "")})
            self._rebooting()
        else:
            # у DroneBridge этих endpoints нет (только GET статики и настройки)
            self._send_json({"error": "not found"}, 404)


class MockNode:
    """Двойник узла на 127.0.0.1:<случайный порт>."""

    def __init__(self, firmware="dronebridge", down_s=0.6):
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), _Handler)
        is_blimp = firmware != "dronebridge"
        self.server.state = {
            "info": dict(BLIMP_INFO if is_blimp else DRONEBRIDGE_INFO),
            "settings": {"ssid": "SYS_SSID", "wifi_pass": "dronebridge",
                         "esp32_mode": 4, "baud": 57600},
            "settings_posts": [], "reboot_posts": [], "uploads": [],
            "down_until": 0.0, "down_s": down_s, "fail_firmware": False,
            "has_ota": is_blimp, "has_api_reboot": is_blimp,
        }
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    @property
    def host(self) -> str:
        return f"127.0.0.1:{self.server.server_port}"

    @property
    def state(self) -> dict:
        return self.server.state

    def close(self):
        self.server.shutdown()
        self.server.server_close()


@contextlib.contextmanager
def mock_node(firmware="dronebridge", down_s=0.6):
    node = MockNode(firmware=firmware, down_s=down_s)
    try:
        yield node
    finally:
        node.close()


# ---------------------------------------------------------------- опрос


class TestDetectFirmware(unittest.TestCase):
    def test_dronebridge(self):
        self.assertEqual(remote.detect_firmware(DRONEBRIDGE_INFO), remote.FW_DRONEBRIDGE)

    def test_blimp(self):
        self.assertEqual(remote.detect_firmware(BLIMP_INFO), remote.FW_BLIMP)

    def test_unknown(self):
        self.assertEqual(remote.detect_firmware({}), remote.FW_UNKNOWN)

    def test_version_strings(self):
        self.assertEqual(remote.firmware_version(DRONEBRIDGE_INFO),
                         "2.4.1 (build 23)")
        self.assertEqual(remote.firmware_version(BLIMP_INFO), "0.2.0")


class TestOtaCapability(unittest.TestCase):
    def test_dronebridge_not_supported_with_limitation(self):
        with mock_node("dronebridge") as node:
            cap = remote.ota_capability(node.host, timeout=2.0)
        self.assertFalse(cap.supported)
        self.assertEqual(cap.firmware, remote.FW_DRONEBRIDGE)
        self.assertIn("DroneBridge", cap.reason)
        self.assertIn("rfc2217", cap.reason)  # подсказка про serial-over-IP

    def test_blimp_supported(self):
        with mock_node("blimp") as node:
            cap = remote.ota_capability(node.host, timeout=2.0)
        self.assertTrue(cap.supported)
        self.assertEqual(cap.firmware, remote.FW_BLIMP)
        self.assertEqual(cap.version, "0.2.0")

    def test_unreachable(self):
        with mock_node("blimp") as node:
            host = node.host
        cap = remote.ota_capability(host, timeout=1.0)
        self.assertFalse(cap.supported)
        self.assertIn("не отвечает", cap.reason)


# ---------------------------------------------------------------- reboot


class TestRebootNode(unittest.TestCase):
    def test_settings_echo_reboot(self):
        """DroneBridge: перепост текущих настроек = перезагрузка (save-and-reboot)."""
        with mock_node("dronebridge", down_s=0.5) as node:
            result = remote.reboot_node(node.host, timeout=2.0,
                                        poll_interval=0.05, up_timeout=5.0)
            self.assertTrue(result.ok)
            self.assertEqual(result.method, "settings")
            self.assertTrue(result.verified)
            # ушёл ровно один POST /api/settings с теми же настройками
            self.assertEqual(len(node.state["settings_posts"]), 1)
            self.assertEqual(node.state["settings_posts"][0], node.state["settings"])
            self.assertEqual(node.state["reboot_posts"], [])

    def test_api_reboot_when_capability(self):
        with mock_node("blimp", down_s=0.5) as node:
            result = remote.reboot_node(node.host, timeout=2.0,
                                        poll_interval=0.05, up_timeout=5.0)
            self.assertTrue(result.ok)
            self.assertEqual(result.method, "api")
            self.assertTrue(result.verified)
            self.assertEqual(len(node.state["reboot_posts"]), 1)
            self.assertEqual(node.state["settings_posts"], [])

    def test_unreachable_node(self):
        with mock_node("dronebridge") as node:
            host = node.host
        result = remote.reboot_node(host, timeout=1.0, wait=False)
        self.assertFalse(result.ok)
        self.assertTrue(any("ошибка" in line for line in result.log))

    def test_no_wait(self):
        with mock_node("dronebridge", down_s=0.5) as node:
            result = remote.reboot_node(node.host, timeout=2.0, wait=False)
            self.assertTrue(result.ok)
            self.assertFalse(result.verified)

    def test_restart_not_observed(self):
        """Узел не пропадает (down_s=0): перезагрузка не подтверждена, но ok."""
        with mock_node("dronebridge", down_s=0.0) as node:
            result = remote.reboot_node(node.host, timeout=2.0,
                                        down_timeout=0.4, poll_interval=0.05)
            self.assertTrue(result.ok)
            self.assertFalse(result.verified)
            self.assertTrue(any("не наблюдалась" in l for l in result.log))

    def test_node_does_not_come_back(self):
        with mock_node("dronebridge", down_s=30.0) as node:
            result = remote.reboot_node(node.host, timeout=2.0,
                                        down_timeout=2.0, up_timeout=0.4,
                                        poll_interval=0.05)
            self.assertTrue(result.ok)          # команду принял
            self.assertFalse(result.verified)   # но не вернулся
            self.assertTrue(any("не вернулся" in l for l in result.log))


# ---------------------------------------------------------------- OTA по HTTP


class TestOtaHttp(unittest.TestCase):
    def _image(self, td: Path, data: bytes) -> Path:
        p = td / "app.bin"
        p.write_bytes(data)
        return p

    def test_upload_and_verify(self):
        payload = b"\xe9" + bytes(range(256)) * 8  # «app-образ» ~2 КБ
        progress = []
        with tempfile.TemporaryDirectory() as tdd, mock_node("blimp", down_s=0.5) as node:
            image = self._image(Path(tdd), payload)
            result = remote.ota_http(
                node.host, image, timeout=5.0, poll_interval=0.05,
                up_timeout=5.0,
                on_progress=lambda frac, stage: progress.append((frac, stage)))
        self.assertTrue(result.ok)
        self.assertTrue(result.verified)
        self.assertEqual(result.method, "http")
        self.assertEqual(result.bytes_sent, len(payload))
        self.assertEqual(node.state["uploads"], [payload])
        self.assertEqual(result.version_before, "0.2.0")
        self.assertEqual(result.version_after, "0.2.0")
        # прогресс монотонный и заканчивается 100%
        fracs = [f for f, _ in progress]
        self.assertEqual(fracs, sorted(fracs))
        self.assertEqual(fracs[-1], 1.0)
        self.assertIn("upload", {s for _, s in progress})

    def test_upload_error(self):
        with tempfile.TemporaryDirectory() as tdd, mock_node("blimp") as node:
            node.state["fail_firmware"] = True
            image = self._image(Path(tdd), b"\xe9\x00")
            result = remote.ota_http(node.host, image, timeout=5.0, wait=False)
        self.assertFalse(result.ok)

    def test_upload_to_dronebridge_fails_cleanly(self):
        """У DroneBridge endpoint /api/firmware нет — ошибка, не падение."""
        with tempfile.TemporaryDirectory() as tdd, mock_node("dronebridge") as node:
            image = self._image(Path(tdd), b"\xe9\x00")
            result = remote.ota_http(node.host, image, timeout=5.0, wait=False)
        self.assertFalse(result.ok)
        self.assertTrue(any("ошибка" in l for l in result.log))


# ---------------------------------------------------------------- app-образ


class TestResolveAppImage(unittest.TestCase):
    def test_direct_file(self):
        with tempfile.TemporaryDirectory() as tdd:
            p = Path(tdd) / "blimp_node.bin"
            p.write_bytes(b"\xe9")
            self.assertEqual(remote.resolve_app_image(str(p)), p)

    def test_dir_with_flash_args(self):
        with tempfile.TemporaryDirectory() as tdd:
            d = Path(tdd)
            (d / "db_esp32.bin").write_bytes(b"app")
            (d / "bootloader.bin").write_bytes(b"bl")
            (d / "flash_args.txt").write_text(
                "--flash_mode dio --flash_size 2MB --flash_freq 80m\n"
                "0x0 bootloader.bin\n0x8000 partition-table.bin\n"
                "0x10000 db_esp32.bin\n0x190000 www.bin\n")
            img = remote.resolve_app_image(str(d))
        self.assertEqual(img.name, "db_esp32.bin")  # запись app-раздела 0x10000

    def test_dir_with_single_bin(self):
        with tempfile.TemporaryDirectory() as tdd:
            d = Path(tdd)
            (d / "blimp_node.bin").write_bytes(b"\xe9")
            self.assertEqual(remote.resolve_app_image(str(d)).name, "blimp_node.bin")

    def test_dronebridge_release_layout(self):
        with tempfile.TemporaryDirectory() as tdd:
            root = Path(tdd)
            d = root / "DroneBridge_ESP32_v2_4_1_stable" / "esp32s3"
            d.mkdir(parents=True)
            (d / "db_esp32.bin").write_bytes(b"app")
            (d / "flash_args.txt").write_text(
                "0x0 bootloader.bin\n0x10000 db_esp32.bin\n")
            img = remote.resolve_app_image("dronebridge", release_root=root)
        self.assertEqual(img.name, "db_esp32.bin")

    def test_missing(self):
        with self.assertRaises(remote.RemoteError):
            remote.resolve_app_image("/nonexistent/path/app.bin")

    def test_dir_without_app_image(self):
        with tempfile.TemporaryDirectory() as tdd:
            d = Path(tdd)
            (d / "a.bin").write_bytes(b"x")
            (d / "b.bin").write_bytes(b"y")
            with self.assertRaises(remote.RemoteError):
                remote.resolve_app_image(str(d))


# ---------------------------------------------------------------- диспетчер


def _fake_flash_result(port, ok=True):
    from flasher import FlashResult
    return FlashResult(port=port, chip=ChipInfo(chip="esp32s3"),
                       variant_dir=Path("/tmp/fake-release/esp32s3"), ok=ok)


class TestDispatch(unittest.TestCase):
    def test_host_with_ota_goes_http(self):
        with tempfile.TemporaryDirectory() as tdd, mock_node("blimp", down_s=0.3) as node:
            image = Path(tdd) / "app.bin"
            image.write_bytes(b"\xe9\x01\x02")
            target = nodes.NodeDef(name="air5", port="", host=node.host)
            with mock.patch("remote.flasher.flash_node") as fm:
                result = remote.ota_node(target, fw=str(image), timeout=5.0,
                                         poll_interval=0.05)
            fm.assert_not_called()
        self.assertTrue(result.ok)
        self.assertEqual(result.method, "http")
        self.assertEqual(node.state["uploads"], [b"\xe9\x01\x02"])

    def test_dronebridge_host_without_port_gives_limitation(self):
        with mock_node("dronebridge") as node:
            target = nodes.NodeDef(name="air5", port="", host=node.host)
            result = remote.ota_node(target, fw="dronebridge", timeout=2.0)
        self.assertFalse(result.ok)
        self.assertEqual(result.method, "unsupported")
        self.assertTrue(any("DroneBridge" in l for l in result.log))
        self.assertTrue(any("rfc2217" in l for l in result.log))

    def test_dronebridge_host_falls_back_to_serial(self):
        """Узел в сети без OTA, но serial-порт есть — прошивка через порт."""
        with mock_node("dronebridge") as node:
            target = nodes.NodeDef(name="air5", port="/dev/ttyACM5", host=node.host)
            with mock.patch("remote.flasher.flash_node",
                            return_value=_fake_flash_result("/dev/ttyACM5")) as fm:
                result = remote.ota_node(target, fw="dronebridge", timeout=2.0)
            fm.assert_called_once()
            self.assertFalse(fm.call_args.kwargs["erase"])  # ota: без стирания
        self.assertTrue(result.ok)
        self.assertEqual(result.method, "serial")

    def test_flash_erases_by_default(self):
        target = nodes.NodeDef(name="air5", port="/dev/ttyACM5")
        with mock.patch("remote.flasher.flash_node",
                        return_value=_fake_flash_result("/dev/ttyACM5")) as fm:
            result = remote.flash_node(target, fw="dronebridge")
            self.assertTrue(fm.call_args.kwargs["erase"])
        self.assertTrue(result.ok)
        self.assertEqual(result.method, "serial")

    def test_serial_over_ip_port_used_as_is(self):
        url = "rfc2217://192.168.0.10:4001"
        target = nodes.NodeDef(name="air5", port=url)
        with mock.patch("remote.flasher.flash_node",
                        return_value=_fake_flash_result(url)) as fm:
            result = remote.ota_node(target, fw="dronebridge")
            self.assertEqual(fm.call_args.args[0], url)
        self.assertTrue(result.ok)
        self.assertEqual(result.method, "serial")

    def test_via_serial_skips_http(self):
        with tempfile.TemporaryDirectory() as tdd, mock_node("blimp") as node:
            image = Path(tdd) / "app.bin"
            image.write_bytes(b"\xe9")
            target = nodes.NodeDef(name="air5", port="/dev/ttyACM5", host=node.host)
            with mock.patch("remote.flasher.flash_node",
                            return_value=_fake_flash_result("/dev/ttyACM5")) as fm:
                result = remote.ota_node(target, fw=str(image), via="serial")
            fm.assert_called_once()
        self.assertEqual(result.method, "serial")
        self.assertEqual(node.state["uploads"], [])

    def test_unreachable_host_falls_back_to_serial(self):
        target = nodes.NodeDef(name="air5", port="/dev/ttyACM5",
                               host="127.0.0.1:1")  # закрытый порт
        with mock.patch("remote.flasher.flash_node",
                        return_value=_fake_flash_result("/dev/ttyACM5")) as fm:
            result = remote.ota_node(target, fw="dronebridge", timeout=2.0)
            fm.assert_called_once()
        self.assertTrue(result.ok)
        self.assertEqual(result.method, "serial")

    def test_no_transport_at_all(self):
        target = nodes.NodeDef(name="air5", port="", host="")
        result = remote.ota_node(target)
        self.assertFalse(result.ok)
        self.assertEqual(result.method, "unsupported")


# ---------------------------------------------------------------- CLI


class TestCliRebootOta(unittest.TestCase):
    def test_reboot_via_cli(self):
        with mock_node("dronebridge", down_s=0.5) as node:
            import contextlib as ctx
            import io
            with ctx.redirect_stdout(io.StringIO()) as out:
                rc = cli.main(["reboot", node.host, "--timeout", "2",
                               "--down-timeout", "5", "--up-timeout", "5"])
        self.assertEqual(rc, 0, out.getvalue())
        self.assertEqual(len(node.state["settings_posts"]), 1)

    def test_reboot_unreachable_host_fails(self):
        import contextlib as ctx
        import io
        with ctx.redirect_stdout(io.StringIO()) as out:
            rc = cli.main(["reboot", "127.0.0.1:1", "--timeout", "1",
                           "--no-wait"])
        self.assertEqual(rc, 1)
        self.assertIn("reboot", out.getvalue())

    def test_ota_via_cli_http(self):
        with tempfile.TemporaryDirectory() as tdd, mock_node("blimp", down_s=0.3) as node:
            image = Path(tdd) / "app.bin"
            image.write_bytes(b"\xe9\x22")
            import contextlib as ctx
            import io
            with ctx.redirect_stdout(io.StringIO()) as out:
                rc = cli.main(["ota", node.host, "--fw", str(image),
                               "--timeout", "5", "--up-timeout", "5"])
        self.assertEqual(rc, 0, out.getvalue())
        self.assertEqual(node.state["uploads"], [b"\xe9\x22"])
        self.assertIn("[upload]", out.getvalue())

    def test_ota_dronebridge_reports_limitation(self):
        with mock_node("dronebridge") as node:
            import contextlib as ctx
            import io
            with ctx.redirect_stdout(io.StringIO()) as out:
                rc = cli.main(["ota", node.host, "--timeout", "2"])
        self.assertEqual(rc, 1)
        self.assertIn("DroneBridge", out.getvalue())

    def test_reboot_all_with_registry(self):
        with tempfile.TemporaryDirectory() as tdd, mock_node("blimp", down_s=0.4) as node:
            reg = Path(tdd) / "nodes.csv"
            reg.write_text("name,port,busid,host\n"
                           f"air5,,, {node.host}\n")
            import contextlib as ctx
            import io
            with ctx.redirect_stdout(io.StringIO()) as out:
                rc = cli.main(["--nodes-file", str(reg), "reboot", "--all",
                               "--timeout", "2", "--up-timeout", "5"])
        self.assertEqual(rc, 0, out.getvalue())
        self.assertEqual(len(node.state["reboot_posts"]), 1)


if __name__ == "__main__":
    unittest.main()
