"""Миссии из браузера (D3, issue #28): HTTP API миссий и e2e «в симе».

Полный путь: клик точек (POST точек) -> заливка (транспорт миссий) ->
выполнение на сим-аппарате (семантика waypoint_mission) -> статус «выполнено»
виден через API (его же показывает UI). Поднимается настоящий ThreadingHTTPServer
с FakeBackend (железо отключено) — запросы идут по HTTP, как из браузера.
"""

import _ctx  # noqa: F401
import json
import threading
import time
import unittest
import urllib.error
import urllib.request

from web import backend as be
from web import server as web_server


def request(url, data=None):
    """HTTP-запрос -> (код, JSON-объект или None, сырые байты)."""
    body = json.dumps(data).encode() if data is not None else None
    req = urllib.request.Request(url, data=body, method="POST" if body else "GET")
    if body:
        req.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(req, timeout=10) as resp:
            raw = resp.read()
            code = resp.status
            ctype = resp.headers.get("Content-Type", "")
    except urllib.error.HTTPError as e:
        raw = e.read()
        code = e.code
        ctype = e.headers.get("Content-Type", "")
    data_out = json.loads(raw) if "json" in ctype else None
    return code, data_out, raw


def wait_mission(base, target, states, timeout=15.0):
    """Дождаться состояния миссии (как браузер: поллинг /api/mission)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        _code, data, _ = request(base + "/api/mission")
        for m in data["missions"]:
            if m["target"] == target and m["state"] in states:
                return m
        time.sleep(0.05)
    raise AssertionError(f"миссия {target} не дошла до {states} за {timeout}с")


class MissionApiBase(unittest.TestCase):
    """Общий сервер с FakeBackend для тестов миссий."""

    @classmethod
    def setUpClass(cls):
        cls.backend = be.FakeBackend(step_delay=0.0)
        cls.server = web_server.make_server("127.0.0.1", 0, cls.backend)
        cls.base = f"http://127.0.0.1:{cls.server.server_address[1]}"
        cls.thread = threading.Thread(target=cls.server.serve_forever,
                                      daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()

    def set_points(self, target, points):
        code, data, _ = request(self.base + "/api/mission/points",
                                {"target": target, "points": points})
        self.assertEqual(code, 200, data)
        return data["mission"]

    def post(self, route, body):
        code, data, _ = request(self.base + route, body)
        return code, data


# ================================================================ API миссий


class TestMissionApi(MissionApiBase):
    def test_points_flow_order_edit_clear(self):
        """Клик точек -> список (порядок), правка/замена, очистка."""
        m = self.set_points("probe", [{"x": 1, "y": 2}, {"x": 3, "y": 4, "z": -1}])
        self.assertEqual(m["state"], "draft")
        self.assertEqual([p["x"] for p in m["points"]], [1.0, 3.0])
        self.assertEqual(m["points"][0]["z"], 0.0)  # z необязательна
        # замена списка (правка/удаление) — тем же вызовом
        m = self.set_points("probe", [{"x": 3, "y": 4, "z": -1}])
        self.assertEqual(m["total"], 1)
        # очистка
        m = self.set_points("probe", [])
        self.assertEqual(m["total"], 0)
        self.assertEqual(m["state"], "draft")

    def test_mission_get_lists_all(self):
        self.set_points("probeA", [{"x": 0, "y": 0}])
        self.set_points("probeB", [{"x": 1, "y": 1}])
        code, data, _ = request(self.base + "/api/mission")
        self.assertEqual(code, 200)
        by_target = {m["target"]: m for m in data["missions"]}
        self.assertEqual(by_target["probeA"]["total"], 1)
        self.assertEqual(by_target["probeB"]["total"], 1)

    def test_points_validation_400(self):
        for body in [{"target": "probe"},
                     {"target": "probe", "points": "мусор"},
                     {"target": "probe", "points": [{"x": 1}]},
                     {"target": "probe", "points": [{"x": 1, "y": 2, "w": 3}]},
                     {"target": "probe", "points": [{"x": "a", "y": 2}]},
                     {"target": "", "points": []},
                     {"points": []}]:
            code, data = self.post("/api/mission/points", body)
            self.assertEqual(code, 400, body)
            self.assertFalse(data["ok"])
            self.assertIn("error", data)

    def test_upload_start_cancel_errors_400(self):
        code, data = self.post("/api/mission/start", {"target": "nope"})
        self.assertEqual(code, 400)  # не задана / не залита
        code, data = self.post("/api/mission/cancel", {"target": "nope"})
        self.assertEqual(code, 400)
        self.set_points("probeC", [])
        code, data = self.post("/api/mission/upload", {"target": "probeC"})
        self.assertEqual(code, 400)  # нет точек
        self.set_points("probeC", [{"x": 0, "y": 0}])
        code, data = self.post("/api/mission/start", {"target": "probeC"})
        self.assertEqual(code, 400)  # ещё не залита

    def test_upload_ready_then_cancel(self):
        m = self.set_points("probeD", [{"x": 1, "y": 1}])
        self.assertEqual(m["state"], "draft")
        code, data = self.post("/api/mission/upload", {"target": "probeD"})
        self.assertEqual(code, 200, data)
        self.assertEqual(data["mission"]["state"], "ready")
        code, data = self.post("/api/mission/cancel", {"target": "probeD"})
        self.assertEqual(code, 200, data)
        self.assertEqual(data["mission"]["state"], "cancelled")

    def test_edit_points_while_executing_400(self):
        self.set_points("probeE", [{"x": 100.0, "y": 100.0, "z": -2.0}])
        self.post("/api/mission/upload", {"target": "probeE"})
        self.post("/api/mission/start", {"target": "probeE"})
        try:
            code, data = self.post("/api/mission/points",
                                   {"target": "probeE", "points": []})
            self.assertEqual(code, 400)  # выполняется — правка только после отмены
            code, data = self.post("/api/mission/upload", {"target": "probeE"})
            self.assertEqual(code, 400)
        finally:
            self.post("/api/mission/cancel", {"target": "probeE"})

    def test_events_record_mission_lifecycle(self):
        self.set_points("probeF", [{"x": 1, "y": 1}])
        self.post("/api/mission/upload", {"target": "probeF"})
        self.post("/api/mission/start", {"target": "probeF"})
        self.post("/api/mission/cancel", {"target": "probeF"})
        code, snap, _ = request(self.base + "/api/events?after=0")
        self.assertEqual(code, 200)
        messages = [e["message"] for e in snap["events"]
                    if e["kind"] == "mission" and e["target"] == "probeF"]
        self.assertEqual(messages, [
            "миссия probeF: залита (1 точек)",
            "миссия probeF: старт (1 точек)",
            "миссия probeF: отменена (точка 0/1)"])
        mine = [e for e in snap["events"]
                if e["kind"] == "mission" and e["target"] == "probeF"]
        self.assertEqual(len(mine), 3)


# ================================================================ e2e: миссия из браузера в симе


class TestMissionBrowserToSimE2E(MissionApiBase):
    """Критерий #28: миссия из браузера выполнена в симе (автотест).

    Цепочка как из браузера: клик точек -> заливка -> выполнение -> статус
    «выполнено» (current == total), аппарат прошёл точки по порядку
    (позиции карты у точек миссии), события — в журнале.
    """

    def test_mission_from_browser_completed_in_sim(self):
        target = "air1"
        points = [{"x": 5.0, "y": 5.0, "z": -2.0},
                  {"x": 6.0, "y": 5.0, "z": -2.0},
                  {"x": 6.0, "y": 6.0, "z": -2.0}]

        # 1) клик точек на карте -> список точек миссии (порядок сохранён)
        m = self.set_points(target, points)
        self.assertEqual(m["state"], "draft")
        self.assertEqual(m["points"], points)

        # 2) заливка: миссия ушла аппарату через транспорт миссий
        code, data = self.post("/api/mission/upload", {"target": target})
        self.assertEqual(code, 200, data)
        self.assertEqual(data["mission"]["state"], "ready")
        self.assertEqual(data["mission"]["total"], 3)

        # 3) выполнение на сим-аппарате (position hold по точкам)
        code, data = self.post("/api/mission/start", {"target": target})
        self.assertEqual(code, 200, data)
        self.assertEqual(data["mission"]["state"], "executing")

        # 4) статус «выполнено» виден в UI (API статуса)
        m = wait_mission(self.base, target, ("completed",))
        self.assertEqual(m["current"], 3)
        self.assertEqual(m["total"], 3)

        # 5) аппарат выполнил миссию: трек карты проходит точки по порядку
        code, fleet, _ = request(self.base + "/api/fleet")
        veh = [v for v in fleet["vehicles"] if v["name"] == target][0]
        track = veh["track"]
        self.assertGreaterEqual(len(track), 3)
        for wp in points:
            self.assertTrue(
                any(abs(p["x"] - wp["x"]) <= 0.35 and
                    abs(p["y"] - wp["y"]) <= 0.35 and
                    abs(p["z"] - wp["z"]) <= 0.35 for p in track),
                f"трек не проходит точку {wp}")
        # после выполнения аппарат держит последнюю точку (position hold)
        self.assertLessEqual(abs(veh["x"] - points[-1]["x"]), 0.35)
        self.assertLessEqual(abs(veh["y"] - points[-1]["y"]), 0.35)

        # 6) статус выполнения — в журнале событий (точка расширения #29)
        code, snap, _ = request(self.base + "/api/events?after=0")
        messages = [e["message"] for e in snap["events"] if e["kind"] == "mission"]
        self.assertEqual(messages, [
            f"миссия {target}: залита (3 точек)",
            f"миссия {target}: старт (3 точек)",
            f"миссия {target}: выполнена (3/3 точек)"])


# ================================================================ бэкенд: интеграция компонентов


class TestMissionBackendIntegration(unittest.TestCase):
    """Сим-аппарат миссии <-> карта флота <-> журнал событий (FakeBackend)."""

    def test_sim_vehicle_positions_feed_fleet_map(self):
        b = be.FakeBackend(step_delay=0.0)
        b.mission_points("probe", [{"x": 1.0, "y": 0.0, "z": -1.0}])
        b.mission_upload("probe")
        b.mission_start("probe")
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if b.mission_state()[0]["state"] == "completed":
                break
            time.sleep(0.02)
        else:
            raise AssertionError("миссия probe не выполнена")
        snap = b.fleet_state()
        veh = [v for v in snap["vehicles"] if v["name"] == "probe"][0]
        self.assertEqual(veh["status"], "alive")
        self.assertLessEqual(abs(veh["x"] - 1.0), 0.35)
        self.assertLessEqual(abs(veh["y"] - 0.0), 0.35)
        self.assertLessEqual(abs(veh["z"] + 1.0), 0.35)

    def test_mission_owns_positions_over_motion_feed(self):
        """Заливка переключает аппарат на сим-аппарат миссии (без демо-траектории)."""
        b = be.FakeBackend(step_delay=0.0)
        b.fleet_state()  # демо-движение air1 завело трек
        b.mission_points("air1", [{"x": 0.0, "y": 0.0, "z": -1.0}])
        b.mission_upload("air1")
        b.mission_start("air1")
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            if b.mission_state()[0]["state"] == "completed":
                break
            time.sleep(0.02)
        else:
            raise AssertionError("миссия air1 не выполнена")
        for _ in range(5):
            time.sleep(0.05)
            b.fleet_state()  # демо-подкачка больше не двигает air1
        veh = [v for v in b.fleet_state()["vehicles"] if v["name"] == "air1"][0]
        self.assertLessEqual(abs(veh["x"] - 0.0), 0.35)
        self.assertLessEqual(abs(veh["y"] - 0.0), 0.35)

    def test_mission_events_in_eventlog(self):
        b = be.FakeBackend(step_delay=0.0)
        b.mission_points("probe", [{"x": 0.5, "y": 0.0, "z": 0.0}])
        b.mission_upload("probe")
        b.mission_start("probe")
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if b.mission_state()[0]["state"] == "completed":
                break
            time.sleep(0.02)
        snap = b.events_state()
        kinds = [e["kind"] for e in snap["events"]]
        self.assertEqual(kinds.count("mission"), 3)
        self.assertIn("миссия probe: выполнена (1/1 точек)",
                      [e["message"] for e in snap["events"]])

    def test_real_backend_missions_rejected(self):
        """Реальный FC: сбор точек локально, заливка — честная ошибка (D3-переход)."""
        b = be.RealBackend(nodes_file="/dev/null")
        b.mission_points("air1", [{"x": 0, "y": 0}])  # список точек — локально
        self.assertEqual(b.mission_state()[0]["state"], "draft")
        with self.assertRaises(be.BackendError) as ctx:
            b.mission_upload("air1")
        self.assertIn("MISSION", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
