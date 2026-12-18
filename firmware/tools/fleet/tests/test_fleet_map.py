"""Тесты карты флота: web/fleetmap.py (модель) и её обвязка в бэкенде.

Карта флота (D2, issue #27): треки аппаратов (история позиций с ограничением
длины), якоря UWB, границы зала, статусы «жив/нет данных» и роли
ACTIVE/STANDBY (назначает земля). Позиции — метры, LOCAL_POSITION_NED:
x/y — плоскость зала, z — вниз.
"""

import _ctx  # noqa: F401
import struct
import time
import unittest
from unittest import mock

import mavframes
from web import backend as be
from web import fleetmap


class FakeClock:
    """Детерминированное время для FleetMap (инъекция now=)."""

    def __init__(self, t: float = 100.0):
        self.t = t

    def __call__(self) -> float:
        return self.t


class FakeSer:
    """Фейковый serial-порт (как в test_web_backend): готовые входные байты."""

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


# ================================================================ модель FleetMap


class TestFleetMap(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.map = fleetmap.FleetMap(track_limit=5, stale_after=2.0,
                                     now=self.clock)

    def test_report_accumulates_track(self):
        self.map.report("air1", 1.0, 2.0, -2.5)
        self.clock.t += 0.5
        self.map.report("air1", 1.5, 2.5, -2.4)
        snap = self.map.snapshot()
        self.assertEqual(len(snap["vehicles"]), 1)
        veh = snap["vehicles"][0]
        self.assertEqual(veh["name"], "air1")
        self.assertEqual(len(veh["track"]), 2)
        self.assertEqual(veh["track"][0], {"x": 1.0, "y": 2.0, "z": -2.5})
        self.assertEqual((veh["x"], veh["y"], veh["z"]), (1.5, 2.5, -2.4))
        self.assertEqual(veh["age"], 0.0)

    def test_track_limit_trims_oldest(self):
        for i in range(8):
            self.map.report("air1", float(i), 0.0, 0.0)
            self.clock.t += 0.1
        veh = self.map.snapshot()["vehicles"][0]
        self.assertEqual(len(veh["track"]), 5)  # лимит из конструктора
        self.assertEqual(veh["track"][0]["x"], 3.0)  # старые отброшены

    def test_set_track_limit_trims_existing(self):
        for i in range(6):
            self.map.report("air1", float(i), 0.0, 0.0)
        self.map.set_track_limit(2)
        veh = self.map.snapshot()["vehicles"][0]
        self.assertEqual(self.map.snapshot()["track_limit"], 2)
        self.assertEqual(len(veh["track"]), 2)
        self.assertEqual(veh["track"][0]["x"], 4.0)

    def test_status_no_data_alive_stale(self):
        snap = self.map.snapshot()
        self.assertEqual(snap["vehicles"], [])  # никого ещё нет
        self.map.set_role("air1", "STANDBY")  # явное действие земли
        snap = self.map.snapshot()
        self.assertEqual(snap["vehicles"][0]["status"], "no_data")  # позиций нет
        self.assertIsNone(snap["vehicles"][0]["x"])
        self.map.report("air1", 1.0, 1.0, 0.0)
        self.assertEqual(self.map.snapshot()["vehicles"][0]["status"], "alive")
        self.clock.t += 3.0  # старше stale_after=2.0
        veh = self.map.snapshot()["vehicles"][0]
        self.assertEqual(veh["status"], "no_data")  # «нет данных»
        self.assertEqual(veh["age"], 3.0)
        self.assertEqual(veh["x"], 1.0)  # последняя известная позиция сохраняется

    def test_role_assignment_and_demotion(self):
        self.map.report("air1", 0.0, 0.0, 0.0)
        self.map.report("air2", 1.0, 0.0, 0.0)
        self.map.set_role("air1", "ACTIVE")
        self.map.set_role("air2", "STANDBY")
        roles = {v["name"]: v["role"] for v in self.map.snapshot()["vehicles"]}
        self.assertEqual(roles, {"air1": "ACTIVE", "air2": "STANDBY"})
        # новый ACTIVE — старый уходит в STANDBY (software-plan §3.6)
        self.map.set_role("air2", "ACTIVE")
        roles = {v["name"]: v["role"] for v in self.map.snapshot()["vehicles"]}
        self.assertEqual(roles, {"air1": "STANDBY", "air2": "ACTIVE"})

    def test_role_case_insensitive_and_reset(self):
        self.map.report("air1", 0.0, 0.0, 0.0)
        self.map.set_role("air1", "standby")
        self.assertEqual(self.map.snapshot()["vehicles"][0]["role"], "STANDBY")
        self.map.set_role("air1", "")  # сброс -> «нет данных»
        self.assertIsNone(self.map.snapshot()["vehicles"][0]["role"])
        self.map.set_role("air1", None)
        self.assertIsNone(self.map.snapshot()["vehicles"][0]["role"])

    def test_role_unknown_rejected(self):
        with self.assertRaises(fleetmap.FleetMapError):
            self.map.set_role("air1", "PILOT")
        with self.assertRaises(fleetmap.FleetMapError):
            self.map.set_role("", "ACTIVE")
        with self.assertRaises(fleetmap.FleetMapError):
            self.map.set_role("air1", 42)

    def test_anchors_set_and_clear(self):
        self.map.set_anchors([{"id": "A1", "x": 0, "y": 0, "z": 2.4},
                              {"id": "A2", "x": 20, "y": 0}])
        snap = self.map.snapshot()
        self.assertEqual(snap["anchors"][0], {"id": "A1", "x": 0.0,
                                              "y": 0.0, "z": 2.4})
        self.assertEqual(snap["anchors"][1]["z"], 0.0)  # z необязателен
        self.map.set_anchors([])
        self.assertEqual(self.map.snapshot()["anchors"], [])

    def test_anchors_validation(self):
        cases = [
            {"anchors": "A1"},                      # не список
            [{"x": 0, "y": 0}],                     # нет id
            [{"id": " ", "x": 0, "y": 0}],          # пустой id
            [{"id": "A1", "x": 0, "y": 0},
             {"id": "A1", "x": 1, "y": 1}],         # повтор id
            [{"id": "A1", "x": "нет", "y": 0}],     # не число
            [{"id": "A1", "x": 0}],                 # нет y
            [{"id": "A1", "x": 0, "y": 0, "q": 1}],  # неизвестное поле
            ["A1"],                                 # не объект
        ]
        for anchors in cases:
            with self.assertRaises(fleetmap.FleetMapError, msg=anchors):
                self.map.set_anchors(anchors)

    def test_hall_config(self):
        self.map.set_hall({"x_min": -1.0, "x_max": 21.0,
                           "y_min": -1.0, "y_max": 15.0})
        self.assertEqual(self.map.snapshot()["hall"],
                         {"x_min": -1.0, "x_max": 21.0,
                          "y_min": -1.0, "y_max": 15.0})
        self.map.set_hall(None)  # авто-масштаб
        self.assertIsNone(self.map.snapshot()["hall"])

    def test_hall_validation(self):
        cases = [
            "зал",                                              # не объект
            {"x_min": 0, "x_max": 10, "y_min": 0},              # нет поля
            {"x_min": 0, "x_max": 10, "y_min": 0, "y_max": 5,
             "z": 1},                                           # лишнее поле
            {"x_min": 10, "x_max": 10, "y_min": 0, "y_max": 5},  # min == max
            {"x_min": 0, "x_max": 10, "y_min": 5, "y_max": 5},
            {"x_min": 0, "x_max": 10, "y_min": 0, "y_max": "5"},  # не число
        ]
        for hall in cases:
            with self.assertRaises(fleetmap.FleetMapError, msg=hall):
                self.map.set_hall(hall)

    def test_track_limit_validation(self):
        for bad in (0, -1, 2.5, "10", None, True, fleetmap.MAX_TRACK_LIMIT + 1):
            with self.assertRaises(fleetmap.FleetMapError, msg=bad):
                self.map.set_track_limit(bad)
        self.map.set_track_limit(fleetmap.MAX_TRACK_LIMIT)  # граница ок

    def test_report_validation(self):
        for args in [(" ", 0, 0, 0), ("", 0, 0, 0), (42, 0, 0, 0),
                     ("air1", "x", 0, 0), ("air1", 0, None, 0),
                     ("air1", 0, 0, float("nan")), ("air1", float("inf"), 0, 0)]:
            with self.assertRaises(fleetmap.FleetMapError, msg=args):
                self.map.report(*args)

    def test_snapshot_rounding(self):
        self.map.report("air1", 1.23456, 2.0 / 3.0, -0.0004)
        veh = self.map.snapshot()["vehicles"][0]
        self.assertEqual(veh["x"], 1.235)
        self.assertEqual(veh["y"], 0.667)
        self.assertEqual(veh["z"], -0.0)

    def test_vehicles_sorted_by_name(self):
        for name in ("zzz", "aaa", "mmm"):
            self.map.report(name, 0.0, 0.0, 0.0)
        names = [v["name"] for v in self.map.snapshot()["vehicles"]]
        self.assertEqual(names, ["aaa", "mmm", "zzz"])


# ================================================================ изменения карты (D4)


class TestFleetMapChanges(unittest.TestCase):
    """Изменения карты для журнала событий: роли (в т.ч. передача) и связь."""

    def setUp(self):
        self.clock = FakeClock()
        self.map = fleetmap.FleetMap(track_limit=5, stale_after=2.0,
                                     now=self.clock)

    def test_role_change_recorded(self):
        self.map.set_role("air1", "ACTIVE")
        self.assertEqual(self.map.drain_changes(), [
            {"kind": "role", "name": "air1", "from": None, "to": "ACTIVE"},
            # явное действие земли заводит аппарат: первый статус — «нет данных»
            {"kind": "link", "name": "air1", "from": None, "to": "no_data"}])
        self.assertEqual(self.map.drain_changes(), [])  # повторно — пусто

    def test_role_same_value_no_change(self):
        self.map.set_role("air1", "STANDBY")
        self.map.drain_changes()
        self.map.set_role("air1", "STANDBY")  # то же значение — не событие
        self.assertEqual(self.map.drain_changes(), [])

    def test_role_transfer_records_demotion(self):
        self.map.set_role("air1", "ACTIVE")
        self.map.drain_changes()
        self.map.set_role("air2", "ACTIVE")  # передача роли (§3.6)
        changes = self.map.drain_changes()
        self.assertEqual(changes, [
            {"kind": "role", "name": "air1", "from": "ACTIVE", "to": "STANDBY"},
            {"kind": "role", "name": "air2", "from": None, "to": "ACTIVE"},
            {"kind": "link", "name": "air2", "from": None, "to": "no_data"}])

    def test_role_reset_recorded(self):
        self.map.set_role("air1", "ACTIVE")
        self.map.drain_changes()
        self.map.set_role("air1", None)
        self.assertEqual(self.map.drain_changes(), [
            {"kind": "role", "name": "air1", "from": "ACTIVE", "to": None}])

    def test_link_loss_and_restore(self):
        self.map.report("air1", 1.0, 1.0, 0.0)
        self.assertEqual(self.map.drain_changes(), [
            {"kind": "link", "name": "air1", "from": None, "to": "alive"}])
        self.clock.t += 3.0  # старше stale_after=2.0
        self.assertEqual(self.map.drain_changes(), [
            {"kind": "link", "name": "air1", "from": "alive", "to": "no_data"}])
        self.map.report("air1", 2.0, 2.0, 0.0)  # восстановление
        self.assertEqual(self.map.drain_changes(), [
            {"kind": "link", "name": "air1", "from": "no_data", "to": "alive"}])
        self.assertEqual(self.map.drain_changes(), [])

    def test_status_evaluated_without_snapshot(self):
        # переходы фиксируются в drain_changes и без вызова snapshot
        self.map.report("air1", 1.0, 1.0, 0.0)
        self.map.drain_changes()
        self.clock.t += 5.0
        changes = self.map.drain_changes()
        self.assertEqual(changes[-1]["to"], "no_data")

    def test_snapshot_evaluation_records_same_transition(self):
        self.map.report("air1", 1.0, 1.0, 0.0)
        self.map.snapshot()
        self.map.drain_changes()  # сброс появления
        self.clock.t += 5.0
        self.map.snapshot()  # переход зафиксирован и без drain
        changes = self.map.drain_changes()
        self.assertEqual(changes, [
            {"kind": "link", "name": "air1", "from": "alive", "to": "no_data"}])

    def test_changes_mixed_chronological(self):
        self.map.report("air1", 1.0, 1.0, 0.0)
        self.map.set_role("air1", "ACTIVE")
        changes = self.map.drain_changes()
        self.assertEqual([c["kind"] for c in changes], ["link", "role"])

    def test_role_map(self):
        self.map.set_role("air1", "ACTIVE")
        self.map.set_role("air2", "STANDBY")
        self.assertEqual(self.map.role_map(),
                         {"air1": "ACTIVE", "air2": "STANDBY"})


# ================================================================ бэкенд: FakeBackend


class TestFakeBackendFleet(unittest.TestCase):
    """Критерий: живая карта с >=2 аппаратами (без железа, фикстура)."""

    def setUp(self):
        self.backend = be.FakeBackend(step_delay=0.0)

    def test_live_map_two_vehicles_with_dynamics(self):
        s1 = self.backend.fleet_state()
        names = [v["name"] for v in s1["vehicles"]]
        self.assertGreaterEqual(len(names), 2, "на карте должно быть >=2 аппаратов")
        for veh in s1["vehicles"]:
            self.assertEqual(veh["status"], "alive")
            self.assertIsNotNone(veh["x"])
            self.assertGreaterEqual(len(veh["track"]), 1)
        time.sleep(0.15)
        s2 = self.backend.fleet_state()
        before = {v["name"]: v for v in s1["vehicles"]}
        after = {v["name"]: v for v in s2["vehicles"]}
        for name in names:
            # треки растут, позиции меняются (динамика)
            self.assertGreater(len(after[name]["track"]),
                               len(before[name]["track"]), name)
            self.assertNotEqual(after[name]["track"][-1],
                                before[name]["track"][-1], name)
            self.assertEqual(after[name]["status"], "alive", name)

    def test_track_capped_at_limit(self):
        self.backend.fleet_configure({"track_limit": 3})
        for _ in range(6):
            time.sleep(0.01)
            self.backend.fleet_state()
        for veh in self.backend.fleet_state()["vehicles"]:
            self.assertLessEqual(len(veh["track"]), 3, veh["name"])

    def test_monitor_telemetry_feeds_fleet(self):
        """Адаптер: LOCAL_POSITION_NED из монитора -> позиция на карте."""
        self.backend.monitor_start("gnd")
        try:
            deadline = time.monotonic() + 3.0
            veh = None
            while time.monotonic() < deadline:
                fleet = self.backend.fleet_state()
                found = [v for v in fleet["vehicles"] if v["name"] == "gnd"]
                if found and found[0]["track"]:
                    veh = found[0]
                    break
                time.sleep(0.05)
            self.assertIsNotNone(veh, "монитор должен кормить карту позициями")
            self.assertEqual(veh["status"], "alive")
            # синтетический LOCAL_POSITION_NED: x=10*sin(t/5) и т.п. (фикстура)
            self.assertLessEqual(abs(veh["x"]), 10.0)
            self.assertLessEqual(abs(veh["y"]), 8.0)
            self.assertGreater(len(veh["track"]), 0)
        finally:
            self.backend.monitor_stop()

    def test_fleet_configure_anchors_and_hall(self):
        self.backend.fleet_configure({
            "anchors": [{"id": "A1", "x": 0, "y": 0, "z": 2.4},
                        {"id": "A2", "x": 20, "y": 0, "z": 2.4}],
            "hall": {"x_min": -1, "x_max": 21, "y_min": -1, "y_max": 15},
            "track_limit": 50,
        })
        snap = self.backend.fleet_state()
        self.assertEqual([a["id"] for a in snap["anchors"]], ["A1", "A2"])
        self.assertEqual(snap["hall"]["x_max"], 21.0)
        self.assertEqual(snap["track_limit"], 50)

    def test_fleet_configure_bad(self):
        for cfg in [{"bogus": 1},
                    {"anchors": [{"id": "", "x": 0, "y": 0}]},
                    {"hall": {"x_min": 5, "x_max": 1, "y_min": 0, "y_max": 2}},
                    {"track_limit": 0},
                    {"track_limit": 1.5}]:
            with self.assertRaises(be.BackendError, msg=cfg):
                self.backend.fleet_configure(cfg)

    def test_fleet_role(self):
        self.backend.fleet_role("air1", "ACTIVE")
        self.backend.fleet_role("air2", "STANDBY")
        roles = {v["name"]: v["role"] for v in self.backend.fleet_state()["vehicles"]}
        self.assertEqual(roles, {"air1": "ACTIVE", "air2": "STANDBY"})
        self.backend.fleet_role("air2", "ACTIVE")
        roles = {v["name"]: v["role"] for v in self.backend.fleet_state()["vehicles"]}
        self.assertEqual(roles, {"air1": "STANDBY", "air2": "ACTIVE"})
        self.backend.fleet_role("air2", None)  # сброс -> «нет данных»
        roles = {v["name"]: v["role"] for v in self.backend.fleet_state()["vehicles"]}
        self.assertIsNone(roles["air2"])

    def test_fleet_role_bad(self):
        with self.assertRaises(be.BackendError):
            self.backend.fleet_role("", "ACTIVE")
        with self.assertRaises(be.BackendError):
            self.backend.fleet_role("air1", "PILOT")

    def test_fleet_report_external_feed(self):
        """Минимальный адаптер приёма позиций извне (мост/сим-feed)."""
        self.backend.fleet_report("probe1", 1.0, 2.0, -0.5)
        veh = [v for v in self.backend.fleet_state()["vehicles"]
               if v["name"] == "probe1"]
        self.assertEqual(len(veh), 1)
        self.assertEqual((veh[0]["x"], veh[0]["y"], veh[0]["z"]),
                         (1.0, 2.0, -0.5))
        self.assertEqual(veh[0]["status"], "alive")

    def test_fleet_report_bad(self):
        for args in [("", 0, 0, 0), ("p", "x", 0, 0),
                     ("p", 0, float("nan"), 0), ("p", None, 0, 0)]:
            with self.assertRaises(be.BackendError, msg=args):
                self.backend.fleet_report(*args)


# ================================================================ бэкенд: RealBackend


class TestRealBackendFleetFeed(unittest.TestCase):
    """Адаптер телеметрия->карта на моках ядра (железо отключено)."""

    def test_monitor_telemetry_feeds_fleet(self):
        backend = be.RealBackend()
        # LOCAL_POSITION_NED (msgid 32): time_boot_ms, x, y, z, vx, vy, vz
        payload = struct.pack("<Iffffff", 1000, 1.5, -2.5, -0.5, 0.0, 0.0, 0.0)
        chunk = mavframes.build_frame_v2(32, payload)
        ser = FakeSer([chunk])
        with mock.patch("web.backend.safeio.open_checked", return_value=ser):
            backend.monitor_start("/dev/ttyACM0")
            try:
                deadline = time.monotonic() + 3.0
                veh = None
                while time.monotonic() < deadline:
                    found = [v for v in backend.fleet_state()["vehicles"]
                             if v["name"] == "/dev/ttyACM0"]
                    if found and found[0]["track"]:
                        veh = found[0]
                        break
                    time.sleep(0.02)
            finally:
                backend.monitor_stop()
        self.assertIsNotNone(veh, "кадр LOCAL_POSITION_NED должен попасть в трек")
        self.assertEqual((veh["x"], veh["y"], veh["z"]), (1.5, -2.5, -0.5))
        self.assertEqual(len(veh["track"]), 1)  # один кадр — один трек-такт

    def test_monitor_dedup_by_time_boot_ms(self):
        backend = be.RealBackend()
        payload = struct.pack("<Iffffff", 1000, 1.0, 2.0, -0.5, 0.0, 0.0, 0.0)
        chunk = mavframes.build_frame_v2(32, payload)
        ser = FakeSer([chunk, chunk])  # одинаковый time_boot_ms — один такт
        with mock.patch("web.backend.safeio.open_checked", return_value=ser):
            backend.monitor_start("/dev/ttyACM0")
            try:
                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline:
                    found = [v for v in backend.fleet_state()["vehicles"]
                             if v["name"] == "/dev/ttyACM0"]
                    if found and len(found[0]["track"]) >= 1:
                        break
                    time.sleep(0.02)
                time.sleep(0.1)  # дать дойти второму кадру (он не должен добавиться)
                found = [v for v in backend.fleet_state()["vehicles"]
                         if v["name"] == "/dev/ttyACM0"]
            finally:
                backend.monitor_stop()
        self.assertEqual(len(found[0]["track"]), 1)

    def test_roles_via_backend(self):
        backend = be.RealBackend()
        backend.fleet_report("/dev/ttyACM1", 3.0, 4.0, -1.0)
        backend.fleet_role("/dev/ttyACM1", "ACTIVE")
        veh = backend.fleet_state()["vehicles"][0]
        self.assertEqual(veh["role"], "ACTIVE")
        self.assertEqual(veh["status"], "alive")


if __name__ == "__main__":
    unittest.main()
