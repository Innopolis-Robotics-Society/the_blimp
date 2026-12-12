"""Тесты бэкенда веб-интерфейса (web/backend.py): FakeBackend и RealBackend.

RealBackend тестируется на моках (железо отключено): мокаются вызовы ядра
(discover/flasher/provision/linktest/safeio) — сама обвязка работ/логов/форм
проверяется по-настоящему.
"""

import _ctx  # noqa: F401
import contextlib
import io
import struct
import tempfile
import threading
import time
import unittest
from unittest import mock

import cli
import db_params
import discover
import linktest
import mavframes
import rawcmd
import safeio
from esptool_client import ChipInfo
from web import backend as be


class FakeClock:
    """Детерминированное время (инъекция now= в бэкенд)."""

    def __init__(self, t: float = 100.0):
        self.t = t

    def __call__(self) -> float:
        return self.t


def wait_job(job, timeout=5.0):
    """Дождаться завершения работы (демо с step_delay=0 завершается мгновенно)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        snap = job.snapshot(0)
        if snap["status"] != "running":
            return snap
        time.sleep(0.01)
    raise AssertionError(f"работа {job.id} не завершилась за {timeout}с")


class FakeSer:
    """Фейковый serial-порт: готовые входные байты, запись в буфер."""

    def __init__(self, chunks=()):
        self._chunks = list(chunks)
        self.written = b""
        self.closed = False

    def read(self, n):
        if self._chunks:
            return self._chunks.pop(0)
        time.sleep(0.01)
        return b""

    def write(self, data):
        self.written += data

    def reset_input_buffer(self):
        pass

    def close(self):
        self.closed = True


# ================================================================ общее


class TestParamSpecsAndValidation(unittest.TestCase):
    def test_27_specs_in_three_groups(self):
        specs = be.param_specs()
        self.assertEqual(len(specs), 27)
        self.assertEqual(len({s["key"] for s in specs}), 27)
        groups = {s["group"] for s in specs}
        self.assertEqual(groups, {"Wi-Fi / ESP-NOW", "IP / сеть", "Serial / UART"})

    def test_enum_options_present(self):
        specs = {s["key"]: s for s in be.param_specs()}
        self.assertIn("options", specs["esp32_mode"])
        names = [o["name"] for o in specs["esp32_mode"]["options"]]
        self.assertIn("espnow_air", names)
        self.assertIn("options", specs["proto"])
        self.assertTrue(specs["wifi_pass"]["secret"])
        self.assertTrue(specs["espnow_secret"]["secret"])
        self.assertFalse(specs["baud"]["secret"])

    def test_validate_settings_parses_types(self):
        out = be.validate_settings({"esp32_mode": "espnow_gnd", "baud": "115200",
                                    "ssid": "net", "gpio_tx": "17"})
        self.assertEqual(out, {"esp32_mode": 5, "baud": 115200,
                               "ssid": "net", "gpio_tx": 17})

    def test_validate_settings_skips_empty(self):
        self.assertEqual(be.validate_settings({"espnow_secret": "", "baud": ""}), {})

    def test_validate_settings_rejects_bad_values(self):
        with self.assertRaises(be.BackendError):
            be.validate_settings({"baud": "fast"})
        with self.assertRaises(be.BackendError):
            be.validate_settings({"esp32_mode": "turbo"})
        with self.assertRaises(be.BackendError):
            be.validate_settings({"no_such_key": "1"})

    def test_build_settings_with_secret_file(self):
        secret = "A" * 43
        with tempfile.NamedTemporaryFile("w", suffix=".txt") as f:
            f.write(secret + "\n")
            f.flush()
            settings = be.build_settings({"baud": 115200}, secret_file=f.name)
        self.assertEqual(settings["espnow_secret"], secret)
        self.assertEqual(settings["baud"], 115200)
        self.assertEqual(settings["esp32_mode"], 4)  # fleet_defaults

    def test_build_settings_bad_secret_file(self):
        with tempfile.NamedTemporaryFile("w", suffix=".txt") as f:
            f.write("short\n")
            f.flush()
            with self.assertRaises(be.BackendError):
                be.build_settings({}, secret_file=f.name)


class TestJobRunner(unittest.TestCase):
    def test_success_and_streaming_log(self):
        runner = be.JobRunner()
        started = threading.Event()

        def work(job):
            job.emit("line-1")
            started.set()
            job.emit("line-2")
            return {"ok": True}

        job = runner.start("flash", "gnd", work)
        self.assertTrue(started.wait(2.0))
        snap = wait_job(job)
        self.assertEqual(snap["status"], "done")
        self.assertEqual(snap["result"], {"ok": True})
        self.assertEqual(snap["log"], ["line-1", "line-2"])
        self.assertEqual(snap["after"], 2)
        # инкрементальное чтение: after=1 вернёт только хвост
        self.assertEqual(runner.get(job.id).snapshot(1)["log"], ["line-2"])

    def test_error_marks_job_failed(self):
        runner = be.JobRunner()

        def work(job):
            raise RuntimeError("бум")

        snap = wait_job(runner.start("flash", "gnd", work))
        self.assertEqual(snap["status"], "error")
        self.assertIn("бум", snap["result"]["error"])
        self.assertIn("ошибка: бум", snap["log"])

    def test_unknown_job(self):
        with self.assertRaises(be.BackendError):
            be.JobRunner().get("j999")


# ================================================================ FakeBackend


class TestFakeBackend(unittest.TestCase):
    def setUp(self):
        self.backend = be.FakeBackend(step_delay=0.0)

    def test_list_nodes(self):
        nodes = self.backend.list_nodes()
        self.assertEqual([n["name"] for n in nodes], ["gnd", "air1", "air2"])
        gnd = nodes[0]
        self.assertEqual(gnd["chip"], "ESP32-S3")
        self.assertEqual(gnd["mac"], "aa:bb:cc:dd:ee:01")
        self.assertEqual(gnd["firmware"], "2.4.1 (build 23)")
        self.assertEqual(gnd["mode"], "espnow_gnd")
        self.assertEqual(gnd["proto"], "mavlink")
        self.assertTrue(gnd["online"])

    def test_status(self):
        st = self.backend.status()
        self.assertNotIn("demo", st)
        self.assertEqual(st["nodes_registered"], 3)

    def test_refresh_job_logs_all_nodes(self):
        snap = wait_job(self.backend.start_refresh())
        self.assertEqual(snap["result"]["nodes"], 3)
        log = "\n".join(snap["log"])
        for name in ("gnd", "air1", "air2"):
            self.assertIn(f"== {name} (", log)

    def test_node_detail_hides_secrets(self):
        node = self.backend.node_detail("gnd")
        self.assertEqual(node["settings"]["espnow_secret"], "")
        self.assertEqual(node["settings"]["wifi_pass"], "")
        self.assertEqual(node["secrets_hidden"],
                         ["wifi_pass", "espnow_secret"])
        self.assertEqual(node["settings"]["baud"], 57600)

    def test_node_detail_unknown(self):
        with self.assertRaises(be.BackendError):
            self.backend.node_detail("nope")

    def test_node_detail_by_port(self):
        self.assertEqual(self.backend.node_detail("/dev/ttyACM1")["name"], "air1")

    def test_flash_job(self):
        snap = wait_job(self.backend.start_flash("air1", {}))
        self.assertTrue(snap["result"]["ok"])
        log = "\n".join(snap["log"])
        self.assertIn("erase-flash: ok", log)
        self.assertIn("write-flash: ok", log)
        self.assertNotIn("verify", log)

    def test_flash_job_with_provision(self):
        snap = wait_job(self.backend.start_flash("air1", {"provision": True}))
        self.assertTrue(snap["result"]["provision"])
        self.assertIn("verify: ok", "\n".join(snap["log"]))

    def test_provision_job(self):
        settings = db_params.fleet_defaults(None) | {"baud": 115200}
        snap = wait_job(self.backend.start_provision("gnd", settings, {}))
        self.assertTrue(snap["result"]["ok"])
        self.assertTrue(snap["result"]["verified"])
        self.assertIn("baud            = 115200", "\n".join(snap["log"]))

    def test_link_test_job(self):
        snap = wait_job(self.backend.start_link_test(
            "gnd", "air1", {"frames": 20}))
        result = snap["result"]
        self.assertTrue(result["passed"])
        self.assertEqual(len(result["directions"]), 2)
        d0 = result["directions"][0]
        self.assertEqual(d0["direction"], "A->B")
        self.assertEqual(d0["sent"], 20)
        self.assertGreater(d0["avg_ms"], 0)
        self.assertIn("вердикт: PASS", "\n".join(snap["log"]))

    def test_link_test_bad_node(self):
        with self.assertRaises(be.BackendError):
            self.backend.start_link_test("gnd", "nope", {})

    def test_monitor_generates_parsed_traffic(self):
        self.backend.monitor_start("gnd")
        try:
            deadline = time.monotonic() + 3.0
            state = {}
            while time.monotonic() < deadline:
                state = self.backend.monitor_state()
                if state["bytes_total"] > 0:
                    break
                time.sleep(0.05)
            self.assertTrue(state["running"])
            self.assertGreater(state["bytes_total"], 0)
            self.assertIn("HEARTBEAT", state["mav_frames"])
            self.assertIn("LOCAL_POSITION_NED", state["mav_frames"])
            self.assertIn("LINK", state["crsf_frames"])
            self.assertIsNotNone(state["link_stats"])
            self.assertIn("LOCAL_POSITION_NED", state["telemetry"])
            self.assertIn("x", state["telemetry"]["LOCAL_POSITION_NED"])
        finally:
            self.backend.monitor_stop()
        self.assertFalse(self.backend.monitor_state()["running"])

    def test_monitor_start_twice_fails(self):
        self.backend.monitor_start("gnd")
        try:
            with self.assertRaises(be.BackendError):
                self.backend.monitor_start("air1")
        finally:
            self.backend.monitor_stop()

    def test_monitor_unknown_node(self):
        with self.assertRaises(be.BackendError):
            self.backend.monitor_start("nope")

    def test_run_command_discover(self):
        rc, out = self.backend.run_command(["discover", "gnd"])
        self.assertEqual(rc, 0)
        self.assertIn("== /dev/ttyACM0 ==", out)
        self.assertIn("ESP32-S3", out)
        self.assertIn("MAC: aa:bb:cc:dd:ee:01", out)

    def test_run_command_doctor(self):
        rc, out = self.backend.run_command(["doctor"])
        self.assertEqual(rc, 0)
        self.assertIn("usbipd", out)
        self.assertIn("/dev/ttyACM0", out)

    def test_run_command_cmd_raw(self):
        rc, out = self.backend.run_command(["cmd", "gnd", "raw", "fd0102", "--hex"])
        self.assertEqual(rc, 0)
        self.assertIn("отправлено 3 байт", out)
        self.assertIn("fd 09", out)  # hexdump ответа (HEARTBEAT)
        # ответ — валидный MAVLink-кадр (тот же код сборки, что у link-test)
        self.assertIn("получено 21 байт", out)

    def test_run_command_unknown(self):
        with self.assertRaises(be.BackendError):
            self.backend.run_command(["frobnicate"])
        with self.assertRaises(be.BackendError):
            self.backend.run_command([])


# ================================================================ RealBackend


class TestRealBackend(unittest.TestCase):
    def setUp(self):
        self.backend = be.RealBackend()

    def test_status_real(self):
        self.assertNotIn("demo", self.backend.status())

    def test_run_command_allowlist(self):
        with self.assertRaises(be.BackendError):
            self.backend.run_command(["flash", "gnd"])
        with self.assertRaises(be.BackendError):
            self.backend.run_command([])

    def test_run_command_delegates_to_cli(self):
        with mock.patch("cli.main", return_value=0) as m:
            rc, out = self.backend.run_command(["discover", "--all"])
        self.assertEqual(rc, 0)
        m.assert_called_once_with(["discover", "--all"])

    def test_node_detail_redacts_secrets(self):
        info = mock.Mock()
        info.chip = ChipInfo(chip="esp32s3", chip_pretty="ESP32-S3",
                             chip_id="0x1", mac="aa:bb:cc:dd:ee:ff")
        info.settings = {"ssid": "net", "wifi_pass": "hunter22222",
                         "espnow_secret": "A" * 43, "baud": 57600}
        info.extra_keys = {}
        info.http_info = None
        info.errors = []
        with mock.patch("web.backend.discover_mod.discover_port",
                        return_value=info):
            node = self.backend.node_detail("/dev/ttyACM0")
        self.assertEqual(node["settings"]["wifi_pass"], "")
        self.assertEqual(node["settings"]["espnow_secret"], "")
        self.assertEqual(node["settings"]["ssid"], "net")
        self.assertEqual(node["chip"], "ESP32-S3")

    def test_flash_job_calls_flasher(self):
        def fake_flash(port, **kwargs):
            kwargs["on_log"]("чип: ESP32-S3")   # стрим в лог работы по мере появления
            kwargs["on_log"]("write-flash: ok")
            return mock.Mock(ok=True, log=["чип: ESP32-S3", "write-flash: ok"])

        with mock.patch("web.backend.flasher.flash_node",
                        side_effect=fake_flash) as m:
            job = self.backend.start_flash("/dev/ttyACM0", {"fw": "dronebridge"})
            snap = wait_job(job)
        self.assertTrue(snap["result"]["ok"])
        self.assertEqual(snap["log"], ["прошивка /dev/ttyACM0 (/dev/ttyACM0)",
                                       "чип: ESP32-S3", "write-flash: ok"])
        self.assertEqual(m.call_args.args[0], "/dev/ttyACM0")
        self.assertIsNotNone(m.call_args.kwargs["on_log"])

    def test_provision_job_calls_provision_nvs(self):
        result = mock.Mock(ok=True, verified=True, method="nvs",
                           log=["nvs-образ: 24576 байт"])
        settings = db_params.fleet_defaults(None)
        with mock.patch("web.backend.provision_mod.provision_nvs",
                        return_value=result) as m:
            snap = wait_job(self.backend.start_provision("/dev/ttyACM0",
                                                         settings, {}))
        self.assertTrue(snap["result"]["verified"])
        self.assertEqual(m.call_args.args[0], "/dev/ttyACM0")
        self.assertIsNotNone(m.call_args.kwargs["on_log"])

    def test_link_test_job_with_fake_ports(self):
        report = linktest.LinkReport(
            a2b=linktest.DirectionResult("A->B", sent=10, received=10,
                                         latencies_ms=[1.0, 2.0, 3.0]),
            b2a=linktest.DirectionResult("B->A", sent=10, received=0,
                                         latencies_ms=[]))
        pair = [FakeSer(), FakeSer()]
        with mock.patch("web.backend.safeio.open_checked",
                        side_effect=pair), \
             mock.patch("web.backend.linktest.run_link_test",
                        return_value=report):
            snap = wait_job(self.backend.start_link_test(
                "/dev/ttyACM0", "/dev/ttyACM1", {"frames": 10}))
        result = snap["result"]
        self.assertFalse(result["passed"])          # B->A: 0% доставки
        self.assertEqual(result["directions"][0]["avg_ms"], 2.0)
        self.assertIsNone(result["directions"][1]["avg_ms"])  # NaN -> None
        self.assertTrue(pair[0].closed and pair[1].closed)

    def test_link_test_requires_both(self):
        with self.assertRaises(be.BackendError):
            self.backend.start_link_test("", "air1", {})

    def test_monitor_feeds_from_serial(self):
        import struct
        import mavframes
        chunk = mavframes.build_frame_v2(
            0, struct.pack("<IBBBBB", 0, 1, 3, 0, 4, 3))
        ser = FakeSer([chunk, chunk])
        with mock.patch("web.backend.safeio.open_checked", return_value=ser):
            self.backend.monitor_start("/dev/ttyACM0")
            try:
                deadline = time.monotonic() + 3.0
                state = {}
                while time.monotonic() < deadline:
                    state = self.backend.monitor_state()
                    if state["bytes_total"] >= len(chunk) * 2:
                        break
                    time.sleep(0.02)
                self.assertEqual(state["mav_frames"], {"HEARTBEAT": 2})
            finally:
                self.backend.monitor_stop()
        self.assertTrue(ser.closed)

    def test_job_error_reported(self):
        with mock.patch("web.backend.flasher.flash_node",
                        side_effect=OSError("нет порта")):
            snap = wait_job(self.backend.start_flash("/dev/ttyACM0", {}))
        self.assertEqual(snap["status"], "error")
        self.assertIn("нет порта", snap["result"]["error"])


# ================================================================ blimpnet-цепь


class TestBlimpnetChain(unittest.TestCase):
    """Дашборд показывает всю цепь: узлы «по эфиру» из HELLO-таблиц соседей."""

    def _refresh(self, targets, chains):
        backend = be.RealBackend(nodes_file="/no/such/nodes.csv")
        infos = {}
        for i, (name, port) in enumerate(targets):
            chip = ChipInfo(chip="esp32s3", chip_pretty="ESP32-S3",
                            chip_id=f"0x{i}", mac=f"aa:bb:cc:dd:ee:{i:02x}")
            infos[port] = discover.NodeInfo(port=port, chip=chip, settings={})

        def chain_for(port):
            return chains.get(port, {"ok": False, "info": None, "neighbors": []})

        with mock.patch.object(backend, "_targets", return_value=targets), \
             mock.patch("web.backend.discover_mod.discover_port",
                        side_effect=lambda port, **kw: infos[port]), \
             mock.patch("web.backend.nodeconsole_mod.discover_chain",
                        side_effect=chain_for):
            snap = wait_job(backend.start_refresh())
        self.assertEqual(snap["status"], "done")
        return {n["name"]: n for n in backend.list_nodes()}

    def test_air_neighbors_in_list(self):
        chains = {"/dev/ttyACM0": {
            "ok": True,
            "info": {"node_id": 0x0012, "role": "air", "channel": 1},
            "neighbors": [
                {"node_id": 0x0011, "role": 0, "app_ver": 1,
                 "hops": 0, "last_seen_ms": 100, "hellos": 5},
                {"node_id": 0x0001, "role": 1, "app_ver": 1,
                 "hops": 1, "last_seen_ms": 9000, "hellos": 2},
            ]}}
        nodes = self._refresh([("gnd", "/dev/ttyACM0")], chains)
        self.assertEqual(set(nodes), {"gnd", "ESP борт1", "FC борт1"})
        usb = nodes["gnd"]
        self.assertEqual(usb["link"], "usb")
        self.assertEqual(usb["node_id"], 0x0012)
        air = nodes["ESP борт1"]
        self.assertEqual(air["link"], "espnow")
        self.assertEqual(air["via"], "gnd")
        self.assertTrue(air["online"])            # HELLO 100 мс назад
        fc = nodes["FC борт1"]
        self.assertFalse(fc["online"])            # 9 с > 5 с
        self.assertEqual(fc["hops"], 1)

    def test_usb_entry_wins_over_air_copy(self):
        # одно устройство видно и по USB, и в чужой HELLO-таблице — USB главнее
        chains = {
            "/dev/ttyACM0": {"ok": True,
                             "info": {"node_id": 0x0012, "role": "air"},
                             "neighbors": [{"node_id": 0x0011, "role": 0,
                                            "app_ver": 1, "hops": 0,
                                            "last_seen_ms": 100, "hellos": 5}]},
            "/dev/ttyACM1": {"ok": True,
                             "info": {"node_id": 0x0011, "role": "ground"},
                             "neighbors": []},
        }
        nodes = self._refresh(
            [("air", "/dev/ttyACM0"), ("gnd", "/dev/ttyACM1")], chains)
        self.assertIn("gnd", nodes)
        self.assertEqual(nodes["gnd"]["link"], "usb")
        self.assertNotIn("ESP борт1", nodes)  # та же плата — USB-запись

    def test_foreign_firmware_adds_nothing(self):
        # DroneBridge и т.п. — консоль не наша, цепь не добавляется
        nodes = self._refresh([("db", "/dev/ttyACM0")], {})
        self.assertEqual(set(nodes), {"db"})


class TestNodeCommand(unittest.TestCase):
    """Команды узлам: напрямую (USB) и через шлюз («по эфиру»)."""

    def _backend(self):
        backend = be.RealBackend(nodes_file="/no/such/nodes.csv")
        with backend._cache_lock:
            backend._cache = {
                "gnd": {"name": "gnd", "port": "/dev/ttyACM0",
                        "node_id": 0x0012, "link": "usb", "online": True},
                "ESP борт1": {"name": "ESP борт1", "port": None,
                              "node_id": 0x0011, "link": "espnow",
                              "via": "gnd", "online": True},
                "db": {"name": "db", "port": "/dev/ttyACM2", "link": "usb"},
            }
        return backend

    def test_usb_direct(self):
        backend = self._backend()
        with mock.patch("web.backend.nodeconsole_mod.console_command",
                        return_value=["ok"]) as cc:
            lines = backend.node_command("gnd", "stats")
        self.assertEqual(lines, ["ok"])
        self.assertEqual(cc.call_args.args[1], "stats")

    def test_air_via_gateway_ask(self):
        backend = self._backend()
        with mock.patch("web.backend.nodeconsole_mod.ask_node",
                        return_value=["pong"]) as ask:
            lines = backend.node_command("ESP борт1", "ping 0x0012")
        self.assertEqual(lines, ["pong"])
        self.assertEqual(ask.call_args.args[:2], ("/dev/ttyACM0", 0x0011))
        self.assertEqual(ask.call_args.args[2], "ping 0x0012")

    def test_not_blimpnet_node(self):
        backend = self._backend()
        with self.assertRaises(be.BackendError):
            backend.node_command("db", "info")

    def test_direct_port_without_refresh(self):
        # до опроса кэш пуст: прямой порт обслуживается без discover
        backend = be.RealBackend(nodes_file="/no/such/nodes.csv")
        with mock.patch("web.backend.nodeconsole_mod.console_command",
                        return_value=["ok"]) as cc:
            lines = backend.node_command("/dev/ttyACM2", "info")
        self.assertEqual(lines, ["ok"])
        self.assertEqual(cc.call_args.args[0], "/dev/ttyACM2")

    def test_unknown_name_needs_refresh(self):
        backend = be.RealBackend(nodes_file="/no/such/nodes.csv")
        with self.assertRaises(be.BackendError) as ctx:
            backend.node_command("ESP борт1", "info")
        self.assertIn("Обновить", str(ctx.exception))

    def test_no_answer_is_error(self):
        backend = self._backend()
        with mock.patch("web.backend.nodeconsole_mod.ask_node",
                        return_value=["нет ответа от 0x0011"]):
            with self.assertRaises(be.BackendError):
                backend.node_command("ESP борт1", "info")

    def test_targets_skip_foreign_ports(self):
        # FC на STM32 и пульт — не узлы сети: esptool на их порты не гоняем
        backend = be.RealBackend(nodes_file="/no/such/nodes.csv")
        ports = [
            safeio.PortInfo(device="/dev/ttyACM0", vid=0x1A86, pid=0x55D4),  # CH343 (ESP)
            safeio.PortInfo(device="/dev/ttyACM1", vid=0x0483, pid=0x5740),  # STM32 (FC!)
            safeio.PortInfo(device="/dev/ttyACM2", vid=0x303A, pid=0x1001),  # Espressif USB
        ]
        with mock.patch("web.backend.safeio.list_serial_ports",
                        return_value=ports):
            targets = backend._targets()
        self.assertEqual([t[0] for t in targets], ["/dev/ttyACM0", "/dev/ttyACM2"])


# ================================================================ SysID и журнал событий (D4)


class TestSysIdBackend(unittest.TestCase):
    """Реестр SysID и журнал событий на бэкенде (фикстура, без железа)."""

    def setUp(self):
        self.backend = be.FakeBackend(step_delay=0.0)

    def test_sysid_feed_aggregates_by_sources(self):
        b = self.backend
        b.sysid_feed(42, "gnd")
        b.sysid_feed(42, "bridge", data={"HEARTBEAT": {"type": 2}})
        b.sysid_feed(7, "gnd", name="air1", data={"VFR_HUD": {"alt": 1.2}})
        snap = b.sysid_state()
        self.assertEqual([e["sysid"] for e in snap["sysids"]], [7, 42])
        e7, e42 = snap["sysids"]
        self.assertEqual(e42["sources"], ["bridge", "gnd"])  # агрегация
        self.assertEqual(e42["status"], "alive")
        self.assertEqual(e7["name"], "air1")
        self.assertEqual(e7["last_data"], {"VFR_HUD": {"alt": 1.2}})
        self.assertIsNone(e7["role"])  # роль не выдумана — аппарата нет в ролях

    def test_sysid_roles_assignment_and_transfer(self):
        b = self.backend
        b.sysid_feed(7, "gnd", name="air1")
        b.sysid_feed(43, "gnd", name="air2")
        b.fleet_role("air1", "ACTIVE")  # механизм карты (D2), без дублей
        roles = {e["sysid"]: e["role"] for e in b.sysid_state()["sysids"]}
        self.assertEqual(roles, {7: "ACTIVE", 43: None})
        b.fleet_role("air2", "ACTIVE")  # передача роли
        roles = {e["sysid"]: e["role"] for e in b.sysid_state()["sysids"]}
        self.assertEqual(roles, {7: "STANDBY", 43: "ACTIVE"})
        b.fleet_role("air2", None)  # сброс
        roles = {e["sysid"]: e["role"] for e in b.sysid_state()["sysids"]}
        self.assertEqual(roles, {7: "STANDBY", 43: None})

    def test_sysid_bind_and_unbind(self):
        b = self.backend
        b.sysid_feed(42, "gnd")
        b.sysid_bind(42, "air1")
        entry = {e["sysid"]: e for e in b.sysid_state()["sysids"]}[42]
        self.assertEqual(entry["name"], "air1")
        b.sysid_bind(42, None)
        entry = {e["sysid"]: e for e in b.sysid_state()["sysids"]}[42]
        self.assertIsNone(entry["name"])
        # привязка неизвестного SysID заводит запись (явное действие оператора)
        b.sysid_bind(9, "probe")
        entry = {e["sysid"]: e for e in b.sysid_state()["sysids"]}[9]
        self.assertEqual(entry["name"], "probe")
        self.assertEqual(entry["status"], "no_data")  # данных ещё нет

    def test_sysid_feed_and_bind_bad(self):
        for args in [("x", "gnd"), (300, "gnd"), (0, "gnd"), (True, "gnd"),
                     (1, ""), (1, None)]:
            with self.assertRaises(be.BackendError, msg=args):
                self.backend.sysid_feed(*args)
        with self.assertRaises(be.BackendError):
            self.backend.sysid_feed(1, "gnd", data={"HEARTBEAT": 1})
        with self.assertRaises(be.BackendError):
            self.backend.sysid_bind(300, "air1")
        with self.assertRaises(be.BackendError):
            self.backend.sysid_bind(1, 42)

    def test_monitor_sights_two_sysids(self):
        """Адаптер монитора: поток фикстуры содержит SysID 42 и 7."""
        b = self.backend
        b.monitor_start("gnd")
        try:
            deadline = time.monotonic() + 3.0
            snap = {"sysids": []}
            while time.monotonic() < deadline:
                snap = b.sysid_state()
                if len(snap["sysids"]) >= 2:
                    break
                time.sleep(0.05)
            by_id = {e["sysid"]: e for e in snap["sysids"]}
            self.assertIn(42, by_id, "SysID 42 (свой борт)")
            self.assertIn(7, by_id, "SysID 7 (сосед в эфире)")
            for entry in by_id.values():
                self.assertEqual(entry["sources"], ["gnd"])
                self.assertEqual(entry["status"], "alive")
            self.assertIn("LOCAL_POSITION_NED", by_id[42]["last_data"])
            self.assertIn("VFR_HUD", by_id[7]["last_data"])
        finally:
            b.monitor_stop()


class TestEventsBackend(unittest.TestCase):
    """Журнал событий: команды оператора, роли/передача, потеря связи."""

    def test_events_from_operator_commands(self):
        b = be.FakeBackend(step_delay=0.0)
        b.node_command("gnd", "info")
        b.run_command(["doctor"])
        b.fleet_configure({"track_limit": 40})
        b.monitor_start("gnd")
        b.monitor_stop()
        wait_job(b.start_flash("air1", {}))
        snap = b.events_state()
        self.assertEqual([e["seq"] for e in snap["events"]],
                         sorted(e["seq"] for e in snap["events"]))  # порядок
        by_kind = {}
        for e in snap["events"]:
            by_kind.setdefault(e["kind"], []).append(e["message"])
        self.assertIn("команда узлу gnd: info", by_kind["command"])
        self.assertIn("консоль: doctor", by_kind["command"])
        self.assertIn("конфигурация карты: track_limit", by_kind["command"])
        self.assertIn("монитор: старт (gnd)", by_kind["command"])
        self.assertIn("монитор: остановлен (gnd)", by_kind["command"])
        self.assertIn("работа запущена: flash (air1)", by_kind["command"])

    def test_events_role_assignment_and_transfer(self):
        b = be.FakeBackend(step_delay=0.0)
        b.fleet_role("air1", "ACTIVE")
        b.fleet_role("air2", "ACTIVE")  # передача роли
        roles = [e["message"] for e in b.events_state()["events"]
                 if e["kind"] == "role"]
        self.assertEqual(roles, [
            "роль air1: нет данных → ACTIVE",
            "роль air1: ACTIVE → STANDBY",   # передача: старый ACTIVE ушёл
            "роль air2: нет данных → ACTIVE"])
        # аппарат без данных заведён действием оператора — не «получен статус»
        statuses = [e["message"] for e in b.events_state()["events"]
                    if e["kind"] == "status"]
        self.assertIn("заведён на карте: air1 (нет данных)", statuses)

    def test_events_link_loss_and_restore(self):
        clock = FakeClock()
        b = be.FakeBackend(step_delay=0.0, now=clock)
        b.fleet_report("probe", 1.0, 2.0, -0.5)
        snap = b.events_state()
        self.assertEqual([e["kind"] for e in snap["events"]], ["status"])
        self.assertIn("получен статус: probe — alive", snap["events"][0]["message"])
        clock.t += 6.0  # старше stale_after=5 — потеря связи
        snap = b.events_state(snap["after"])
        self.assertEqual([e["kind"] for e in snap["events"]], ["link"])
        self.assertIn("потеря связи: probe", snap["events"][0]["message"])
        b.fleet_report("probe", 1.0, 2.0, -0.5)  # восстановление
        snap = b.events_state(snap["after"])
        self.assertEqual([e["kind"] for e in snap["events"]], ["link"])
        self.assertIn("восстановление связи: probe", snap["events"][0]["message"])

    def test_events_status_from_new_sysid(self):
        b = be.FakeBackend(step_delay=0.0)
        b.sysid_feed(42, "bridge")
        b.sysid_feed(42, "bridge")  # повторно — не событие
        snap = b.events_state()
        self.assertEqual(len(snap["events"]), 1)
        self.assertEqual(snap["events"][0]["kind"], "status")
        self.assertIn("новый SysID 42 (источник: bridge)",
                      snap["events"][0]["message"])
        self.assertEqual(snap["events"][0]["target"], "SysID 42")

    def test_events_limit_on_backend(self):
        b = be.FakeBackend(step_delay=0.0, event_limit=3)
        for i in range(5):
            b.run_command(["doctor"])
        snap = b.events_state()
        self.assertEqual([e["seq"] for e in snap["events"]], [3, 4, 5])
        self.assertEqual(snap["dropped"], 2)
        self.assertEqual(snap["limit"], 3)

    def test_events_incremental_after(self):
        b = be.FakeBackend(step_delay=0.0)
        b.run_command(["doctor"])
        cursor = b.events_state()["after"]
        b.run_command(["discover", "gnd"])
        snap = b.events_state(cursor)
        self.assertEqual([e["message"] for e in snap["events"]],
                         ["консоль: discover gnd"])
        self.assertFalse(snap["reset"])
        self.assertEqual(b.events_state(snap["after"])["events"], [])

    def test_events_stale_cursor_resyncs(self):
        """Регресс MAJOR-1: устаревший курсор (чужой запуск сервера) -> reset
        и журнал с начала ОДНИМ ответом — без повторных запросов/петель."""
        b = be.FakeBackend(step_delay=0.0)
        b.run_command(["doctor"])
        b.run_command(["discover", "gnd"])
        snap = b.events_state(999)  # seq после рестарта меньше старого курсора
        self.assertTrue(snap["reset"])
        self.assertEqual([e["message"] for e in snap["events"]],
                         ["консоль: doctor", "консоль: discover gnd"])
        self.assertEqual(snap["after"], 2)  # новый курсор уже в ответе
        snap = b.events_state(snap["after"])  # дальше — штатное чтение
        self.assertFalse(snap["reset"])
        self.assertEqual(snap["events"], [])

    def test_events_bad_cursor_rejected(self):
        b = be.FakeBackend(step_delay=0.0)
        for bad in (-1, 2.5, "0", True):
            with self.assertRaises(be.BackendError, msg=bad):
                b.events_state(bad)


class TestRealBackendSysidAdapter(unittest.TestCase):
    """Адаптер монитора -> реестр SysID на моках (железо отключено)."""

    def test_monitor_sights_all_sysids_in_stream(self):
        backend = be.RealBackend()
        # два борта в одном потоке: SysID 1 и 2 (мультиапаратность, §3.6)
        chunk = b"".join([
            mavframes.build_frame_v2(
                0, struct.pack("<IBBBBB", 0, 1, 3, 0, 4, 3), sysid=1),
            mavframes.build_frame_v2(
                32, struct.pack("<Iffffff", 1000, 1.0, 2.0, -0.5,
                                0.0, 0.0, 0.0), sysid=2),
        ])
        ser = FakeSer([chunk])
        with mock.patch("web.backend.safeio.open_checked", return_value=ser):
            backend.monitor_start("/dev/ttyACM0")
            try:
                deadline = time.monotonic() + 3.0
                sysids = []
                while time.monotonic() < deadline:
                    sysids = backend.sysid_state()["sysids"]
                    if len(sysids) >= 2:
                        break
                    time.sleep(0.02)
            finally:
                backend.monitor_stop()
        self.assertEqual([e["sysid"] for e in sysids], [1, 2])
        for entry in sysids:
            self.assertEqual(entry["sources"], ["/dev/ttyACM0"])
            self.assertEqual(entry["status"], "alive")
        self.assertIn("HEARTBEAT", sysids[0]["last_data"])
        self.assertIn("LOCAL_POSITION_NED", sysids[1]["last_data"])

    def test_probe_frames_not_sighted(self):
        # probe-кадры link-test — не телеметрия (как в MonitorStats)
        backend = be.RealBackend()
        ser = FakeSer([mavframes.build_probe_frame(seq=1, ms=1000)])
        with mock.patch("web.backend.safeio.open_checked", return_value=ser):
            backend.monitor_start("/dev/ttyACM0")
            try:
                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline:
                    if backend.monitor_state()["bytes_total"] > 0:
                        break
                    time.sleep(0.02)
                time.sleep(0.1)
            finally:
                backend.monitor_stop()
        self.assertEqual(backend.sysid_state()["sysids"], [])


# ================================================================ CLI: web


class TestCliWebEntry(unittest.TestCase):
    """fleet web: веб всегда поверх реального бэкенда (демо-режима нет)."""

    def _args(self, *extra):
        return cli.build_parser().parse_args(
            ["--nodes-file", "/no/such/nodes.csv", "web", *extra])

    def _cmd_web(self, args):
        with mock.patch("web.server.run_server", return_value=0) as run, \
             contextlib.redirect_stdout(io.StringIO()):
            rc = cli.cmd_web(args)
        return rc, run.call_args.args[2]  # (rc, backend)

    def test_parser_web_flags(self):
        args = self._args("--port", "9090", "--host", "0.0.0.0")
        self.assertIs(args.func, cli.cmd_web)
        self.assertEqual(args.port, 9090)
        self.assertEqual(args.host, "0.0.0.0")

    def test_web_uses_real_backend(self):
        rc, backend = self._cmd_web(self._args())
        self.assertEqual(rc, 0)
        self.assertIsInstance(backend, be.RealBackend)


if __name__ == "__main__":
    unittest.main()
