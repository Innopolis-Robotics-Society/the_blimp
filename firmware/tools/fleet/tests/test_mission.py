"""Тесты модуля миссий (web/mission.py): модель, транспорт, сим-аппарат (D3).

Миссия из браузера: точки (клик) -> заливка (MissionTransport) -> выполнение
(семантика waypoint_mission сима: position hold по точкам, засчёт при
расстоянии <= tol_m) -> статус/прогресс. Транспорт — точка расширения
D3-перехода (позже MAVLink MISSION вместо SimMissionTransport).
"""

import _ctx  # noqa: F401
import threading
import time
import unittest

from web import mission


class FakeTransport(mission.MissionTransport):
    """Скриптованный транспорт: прогресс выставляется тестом, без потоков."""

    def __init__(self):
        self.calls = []
        self.prog = {"state": "ready", "current": 0, "total": 0}
        self.error = None

    def _call(self, name, *args):
        self.calls.append((name, args))
        if self.error is not None:
            raise mission.MissionError(self.error)

    def upload(self, target, points):
        self._call("upload", target, [dict(p) for p in points])

    def start(self, target):
        self._call("start", target)

    def cancel(self, target):
        self._call("cancel", target)

    def progress(self, target):
        self._call("progress", target)
        return dict(self.prog)


# ================================================================ parse_points


class TestParsePoints(unittest.TestCase):
    def test_valid_points_ints_and_z_default(self):
        out = mission.parse_points([{"x": 1, "y": -2}, {"x": 0.5, "y": 3, "z": -1.5}])
        self.assertEqual(out, [{"x": 1.0, "y": -2.0, "z": 0.0},
                               {"x": 0.5, "y": 3.0, "z": -1.5}])

    def test_empty_list_is_clear(self):
        self.assertEqual(mission.parse_points([]), [])

    def test_max_waypoints_accepted(self):
        points = [{"x": i, "y": 0} for i in range(mission.MAX_WAYPOINTS)]
        self.assertEqual(len(mission.parse_points(points)), mission.MAX_WAYPOINTS)

    def test_bad_points_rejected(self):
        cases = [
            "мусор", None, 42, {},                              # не список
            [{"x": 0, "y": 0}] * (mission.MAX_WAYPOINTS + 1),   # больше ёмкости
            [{"x": 0}],                                         # нет y
            [{"y": 0}],                                         # нет x
            [{}],                                               # пустой объект
            [{"x": 0, "y": 0, "z": 0, "w": 1}],                 # неизвестное поле
            [{"x": True, "y": 0}],                              # bool — не число
            [{"x": 0, "y": "oops"}],                            # строка
            [{"x": 0, "y": float("nan")}],                      # NaN
            [{"x": float("inf"), "y": 0}],                      # inf
            [42],                                               # не объект
        ]
        for raw in cases:
            with self.assertRaises(mission.MissionError, msg=raw):
                mission.parse_points(raw)


class BlockingTransport(FakeTransport):
    """Транспорт с управляемой паузой в upload (гонка операций, MAJOR-3)."""

    def __init__(self):
        super().__init__()
        self.upload_started = threading.Event()
        self.release = threading.Event()

    def upload(self, target, points):
        self.upload_started.set()
        self.release.wait(timeout=5.0)
        super().upload(target, points)


# ================================================================ MissionManager


class TestMissionManager(unittest.TestCase):
    def setUp(self):
        self.transport = FakeTransport()
        self.missions = mission.MissionManager(self.transport)

    def test_set_points_draft_snapshot_in_order(self):
        snap = self.missions.set_points(
            "air1", [{"x": 1, "y": 2}, {"x": 3, "y": 4, "z": -1}])
        self.assertEqual(snap["target"], "air1")
        self.assertEqual(snap["state"], "draft")
        self.assertEqual(snap["current"], 0)
        self.assertEqual(snap["total"], 2)
        self.assertEqual([p["x"] for p in snap["points"]], [1.0, 3.0])
        self.assertEqual(self.missions.snapshot()[0], snap)

    def test_set_points_replaces_and_resets_to_draft(self):
        self.missions.set_points("air1", [{"x": 1, "y": 1}])
        self.missions.upload("air1")
        snap = self.missions.set_points("air1", [{"x": 2, "y": 2}])
        self.assertEqual(snap["state"], "draft")
        self.assertEqual(snap["total"], 1)
        self.assertEqual(snap["points"], [{"x": 2.0, "y": 2.0, "z": 0.0}])

    def test_set_points_while_executing_rejected(self):
        self.missions.set_points("air1", [{"x": 1, "y": 1}])
        self.missions.upload("air1")
        self.missions.start("air1")
        with self.assertRaises(mission.MissionError):
            self.missions.set_points("air1", [{"x": 2, "y": 2}])
        with self.assertRaises(mission.MissionError):
            self.missions.upload("air1")

    def test_upload_requires_points(self):
        with self.assertRaises(mission.MissionError):
            self.missions.upload("air1")  # миссии нет
        self.missions.set_points("air1", [])
        with self.assertRaises(mission.MissionError):
            self.missions.upload("air1")  # точек нет

    def test_upload_ready_and_transport_got_points(self):
        self.missions.set_points("air1", [{"x": 1, "y": 2, "z": -1}])
        snap = self.missions.upload("air1")
        self.assertEqual(snap["state"], "ready")
        self.assertEqual(self.transport.calls[0][0], "upload")
        _target, points = self.transport.calls[0][1]
        self.assertEqual(points, [{"x": 1.0, "y": 2.0, "z": -1.0}])

    def test_start_only_after_upload(self):
        with self.assertRaises(mission.MissionError):
            self.missions.start("air1")
        self.missions.set_points("air1", [{"x": 1, "y": 1}])
        with self.assertRaises(mission.MissionError):
            self.missions.start("air1")  # ещё не залита
        self.missions.upload("air1")
        snap = self.missions.start("air1")
        self.assertEqual(snap["state"], "executing")
        with self.assertRaises(mission.MissionError):
            self.missions.start("air1")  # уже выполняется

    def test_progress_sync_current_and_completed(self):
        self.missions.set_points("air1", [{"x": 0, "y": 0}, {"x": 1, "y": 0},
                                          {"x": 2, "y": 0}])
        self.missions.upload("air1")
        self.missions.start("air1")
        self.transport.prog = {"state": "executing", "current": 1, "total": 3}
        snap = self.missions.snapshot()[0]
        self.assertEqual(snap["state"], "executing")
        self.assertEqual(snap["current"], 1)  # текущая точка видна в UI
        self.transport.prog = {"state": "completed", "current": 3, "total": 3}
        snap = self.missions.snapshot()[0]
        self.assertEqual(snap["state"], "completed")
        self.assertEqual(snap["current"], 3)

    def test_completed_mission_notes_change(self):
        self.missions.set_points("air1", [{"x": 0, "y": 0}])
        self.missions.upload("air1")
        self.missions.start("air1")
        self.transport.prog = {"state": "completed", "current": 1, "total": 1}
        self.missions.snapshot()
        messages = [c["message"] for c in self.missions.drain_changes()]
        self.assertEqual(messages, [
            "миссия air1: залита (1 точек)",
            "миссия air1: старт (1 точек)",
            "миссия air1: выполнена (1/1 точек)"])

    def test_cancel_from_ready_and_executing(self):
        self.missions.set_points("air1", [{"x": 0, "y": 0}])
        self.missions.upload("air1")
        snap = self.missions.cancel("air1")
        self.assertEqual(snap["state"], "cancelled")
        self.missions.upload("air1")
        self.missions.start("air1")
        snap = self.missions.cancel("air1")
        self.assertEqual(snap["state"], "cancelled")
        self.assertIn(("cancel", ("air1",)), self.transport.calls)

    def test_cancel_without_mission_rejected(self):
        with self.assertRaises(mission.MissionError):
            self.missions.cancel("air1")
        self.missions.set_points("air1", [{"x": 0, "y": 0}])
        with self.assertRaises(mission.MissionError):
            self.missions.cancel("air1")  # draft — отменять нечего

    def test_external_cancel_from_transport(self):
        self.missions.set_points("air1", [{"x": 0, "y": 0}])
        self.missions.upload("air1")
        self.missions.start("air1")
        self.transport.prog = {"state": "cancelled", "current": 0, "total": 1}
        self.assertEqual(self.missions.snapshot()[0]["state"], "cancelled")

    def test_upload_after_cancel_ready_again(self):
        self.missions.set_points("air1", [{"x": 0, "y": 0}])
        self.missions.upload("air1")
        self.missions.cancel("air1")
        self.assertEqual(self.missions.upload("air1")["state"], "ready")

    def test_drain_changes_clears(self):
        self.missions.set_points("air1", [{"x": 0, "y": 0}])
        self.missions.upload("air1")
        self.assertTrue(self.missions.drain_changes())
        self.assertEqual(self.missions.drain_changes(), [])

    def test_owns_after_upload_not_in_draft(self):
        self.missions.set_points("air1", [{"x": 0, "y": 0}])
        self.assertFalse(self.missions.owns("air1"))  # draft — позиция не наша
        self.missions.upload("air1")
        self.assertTrue(self.missions.owns("air1"))
        self.assertFalse(self.missions.owns("air2"))

    def test_bad_targets_rejected(self):
        for target in ("", "  ", None, 42):
            with self.assertRaises(mission.MissionError, msg=target):
                self.missions.set_points(target, [])
            with self.assertRaises(mission.MissionError, msg=target):
                self.missions.upload(target)

    def test_transport_error_leaves_state(self):
        self.missions.set_points("air1", [{"x": 0, "y": 0}])
        self.transport.error = "нет связи с аппаратом"
        with self.assertRaises(mission.MissionError):
            self.missions.upload("air1")
        self.transport.error = None
        self.assertEqual(self.missions.snapshot()[0]["state"], "draft")

    def test_parallel_edit_and_upload_stay_consistent(self):
        """Атомарность переходов: правка точек ждёт конца заливки (MAJOR-3).

        Без сериализации операций параллельная правка сбрасывала бы точку
        ready после заливки: транспорт летит по старым точкам, API показывает
        новые — тихое расхождение.
        """
        transport = BlockingTransport()
        missions = mission.MissionManager(transport)
        missions.set_points("air1", [{"x": 1, "y": 1}])
        results = {}

        def do_upload():
            results["upload"] = missions.upload("air1")

        thread_upload = threading.Thread(target=do_upload)
        thread_upload.start()
        self.assertTrue(transport.upload_started.wait(timeout=5.0))

        def do_edit():
            results["edit"] = missions.set_points("air1", [{"x": 2, "y": 2}])

        thread_edit = threading.Thread(target=do_edit)
        thread_edit.start()
        time.sleep(0.1)
        self.assertTrue(thread_edit.is_alive(),
                        "правка точек должна ждать конца заливки")
        transport.release.set()
        thread_upload.join(timeout=5.0)
        thread_edit.join(timeout=5.0)
        # после правки — draft с новыми точками (перезаливка явная), а НЕ
        # ready с точками, которых нет в транспорте
        snap = missions.snapshot()[0]
        self.assertEqual(snap["state"], "draft")
        self.assertEqual(snap["points"], [{"x": 2.0, "y": 2.0, "z": 0.0}])
        self.assertEqual(results["upload"]["state"], "ready")
        self.assertEqual(results["edit"]["state"], "draft")
        self.assertEqual(transport.calls[0][1][1],
                         [{"x": 1.0, "y": 1.0, "z": 0.0}])  # транспорт получил P1
        with self.assertRaises(mission.MissionError):
            missions.start("air1")  # незалитая миссия не стартует

    def test_completion_wins_over_cancel(self):
        """Штатное завершение важнее отмены (done до отмены -> completed)."""
        self.missions.set_points("air1", [{"x": 0, "y": 0}])
        self.missions.upload("air1")
        self.missions.start("air1")
        self.transport.prog = {"state": "completed", "current": 1, "total": 1}
        with self.assertRaises(mission.MissionError) as ctx:
            self.missions.cancel("air1")  # отменять нечего — уже выполнена
        self.assertIn("completed", str(ctx.exception))
        snap = self.missions.snapshot()[0]
        self.assertEqual(snap["state"], "completed")
        messages = [c["message"] for c in self.missions.drain_changes()]
        self.assertEqual(messages[-1], "миссия air1: выполнена (1/1 точек)")
        self.assertNotIn("отменена", " ".join(messages))

    def test_done_arriving_during_cancel_marks_completed(self):
        """done, пришедший в момент отмены, даёт completed — не «отменена»."""
        transport = FakeTransport()

        def cancel_and_finish(target):
            transport.calls.append(("cancel", (target,)))
            transport.prog = {"state": "completed", "current": 1, "total": 1}

        transport.cancel = cancel_and_finish
        missions = mission.MissionManager(transport)
        missions.set_points("air1", [{"x": 0, "y": 0}])
        missions.upload("air1")
        missions.start("air1")
        snap = missions.cancel("air1")
        self.assertEqual(snap["state"], "completed")
        self.assertEqual(snap["current"], 1)
        messages = [c["message"] for c in missions.drain_changes()]
        self.assertEqual(messages[-1], "миссия air1: выполнена (1/1 точек)")


# ================================================================ SimVehicle


class TestSimVehicle(unittest.TestCase):
    """Кинематика сим-аппарата повторяет семантику waypoint_mission.hpp."""

    def run_vehicle(self, veh, dt=0.05, max_steps=1000):
        steps = 0
        while veh.state == "executing" and steps < max_steps:
            veh.step(dt)
            steps += 1
        return steps

    def test_follows_waypoints_in_order_and_completes(self):
        veh = mission.SimVehicle([{"x": 1.0, "y": 0.0, "z": 0.0},
                                  {"x": 1.0, "y": 1.0, "z": -1.0},
                                  {"x": 0.0, "y": 1.0, "z": -1.0}],
                                 position=(0.0, 0.0, 0.0))
        veh.start()
        visited = []
        last_index = 0
        for _ in range(1000):
            veh.step(0.05)
            if veh.index != last_index:
                visited.append(veh.points[last_index])
                last_index = veh.index
            if veh.state != "executing":
                break
        self.assertEqual(veh.state, "completed")
        self.assertEqual(visited, [{"x": 1.0, "y": 0.0, "z": 0.0},
                                   {"x": 1.0, "y": 1.0, "z": -1.0},
                                   {"x": 0.0, "y": 1.0, "z": -1.0}])
        self.assertEqual(veh.progress(),
                         {"state": "completed", "current": 3, "total": 3})

    def test_position_converges_within_tolerance(self):
        veh = mission.SimVehicle([{"x": 2.0, "y": 0.0, "z": 0.0}], tol_m=0.3)
        veh.start()
        self.run_vehicle(veh)
        self.assertEqual(veh.state, "completed")
        self.assertLessEqual(abs(veh.position[0] - 2.0), 0.3 + 1e-9)

    def test_reached_uses_all_axes(self):
        veh = mission.SimVehicle([{"x": 1.0, "y": 1.0, "z": -1.0}],
                                 position=(0.0, 0.0, 0.0), tol_m=0.5)
        self.assertFalse(veh.reached())
        veh.position = (1.0, 1.0, -1.0)
        self.assertTrue(veh.reached())
        veh.position = (1.0, 1.0, 0.0)  # по z мимо допуска
        self.assertFalse(veh.reached())

    def test_hold_last_point_after_completed(self):
        veh = mission.SimVehicle([{"x": 1.0, "y": 0.0, "z": 0.0}])
        veh.start()
        self.run_vehicle(veh)
        self.assertEqual(veh.state, "completed")
        final = veh.position
        for _ in range(10):
            veh.step(0.05)
        self.assertEqual(veh.position, final)  # position hold продолжается

    def test_step_respects_speed_cap(self):
        veh = mission.SimVehicle([{"x": 10.0, "y": 0.0, "z": 0.0}],
                                 speed_mps=2.0, tol_m=0.1)
        veh.start()
        veh.step(0.1)
        self.assertAlmostEqual(veh.position[0], 0.2, places=9)  # 2 м/с * 0.1 с

    def test_cancel_freezes_and_reports(self):
        veh = mission.SimVehicle([{"x": 5.0, "y": 0.0, "z": 0.0}])
        veh.start()
        veh.step(0.1)
        veh.cancel()
        pos = veh.position
        veh.step(0.1)
        self.assertEqual(veh.position, pos)
        self.assertEqual(veh.progress()["state"], "cancelled")

    def test_start_twice_and_step_before_start_rejected(self):
        veh = mission.SimVehicle([{"x": 1.0, "y": 0.0, "z": 0.0}])
        veh.step(0.1)  # до start — не движется
        self.assertEqual(veh.position, (0.0, 0.0, 0.0))
        veh.start()
        with self.assertRaises(mission.MissionError):
            veh.start()
        self.assertEqual(veh.progress()["state"], "executing")

    def test_needs_points_and_valid_params(self):
        with self.assertRaises(mission.MissionError):
            mission.SimVehicle([])
        for kwargs in ({"speed_mps": 0}, {"tol_m": 0}, {"speed_mps": -1},
                       {"tol_m": -0.1}, {"speed_mps": "fast"}):
            with self.assertRaises(mission.MissionError, msg=kwargs):
                mission.SimVehicle([{"x": 1, "y": 0}], **kwargs)


# ================================================================ SimMissionTransport


def wait_progress(transport, target, states, timeout=10.0):
    """Дождаться одного из states в прогрессе (тик-поток гоняется фоном)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        progress = transport.progress(target)
        if progress["state"] in states:
            return progress
        time.sleep(0.02)
    raise AssertionError(f"сим-аппарат {target} не дошёл до {states}")


class TestSimMissionTransport(unittest.TestCase):
    def test_upload_start_run_to_completed(self):
        positions = []
        transport = mission.SimMissionTransport(
            on_position=lambda t, x, y, z: positions.append((x, y, z)))
        points = [{"x": 0.5, "y": 0.0, "z": 0.0},
                  {"x": 1.0, "y": 0.5, "z": -0.5}]
        transport.upload("air1", points)
        self.assertEqual(transport.progress("air1"),
                         {"state": "ready", "current": 0, "total": 2})
        transport.start("air1")
        progress = wait_progress(transport, "air1", ("completed",))
        self.assertEqual(progress, {"state": "completed", "current": 2, "total": 2})
        # позиции уходили в карту и закончились у последней точки
        self.assertTrue(positions)
        self.assertLessEqual(
            sum((positions[-1][i] - points[-1][key]) ** 2
                for i, key in enumerate("xyz")) ** 0.5,
            transport.tol_m + 1e-9)

    def test_cancel_mid_run_stops_vehicle(self):
        transport = mission.SimMissionTransport(speed_mps=0.5)
        transport.upload("air1", [{"x": 50.0, "y": 0.0, "z": 0.0}])
        transport.start("air1")
        time.sleep(0.1)
        transport.cancel("air1")
        self.assertEqual(transport.progress("air1")["state"], "cancelled")
        pos = transport._vehicle("air1").position
        time.sleep(0.1)
        self.assertEqual(transport._vehicle("air1").position, pos)

    def test_upload_uses_position_of(self):
        transport = mission.SimMissionTransport(
            position_of=lambda t: (3.0, 4.0, -1.0))
        transport.upload("air1", [{"x": 3.0, "y": 4.0, "z": -1.0}])
        self.assertEqual(transport._vehicle("air1").position, (3.0, 4.0, -1.0))

    def test_progress_unknown_target_rejected(self):
        transport = mission.SimMissionTransport()
        with self.assertRaises(mission.MissionError):
            transport.progress("нет такого")
        with self.assertRaises(mission.MissionError):
            transport.start("нет такого")

    def test_runner_entry_removed_after_completion(self):
        """Штатное завершение: мёртвый поток не остаётся в _runners (MINOR-6)."""
        transport = mission.SimMissionTransport()
        transport.on_position = lambda t, x, y, z: None
        transport.upload("air1", [{"x": 0.1, "y": 0.0, "z": 0.0}])
        transport.start("air1")
        wait_progress(transport, "air1", ("completed",))
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and "air1" in transport._runners:
            time.sleep(0.01)
        self.assertNotIn("air1", transport._runners)


class TestUnsupportedMissionTransport(unittest.TestCase):
    def test_real_fc_missions_rejected_with_hint(self):
        transport = mission.UnsupportedMissionTransport()
        for call in (lambda: transport.upload("air1", [{"x": 0, "y": 0}]),
                     lambda: transport.start("air1"),
                     lambda: transport.cancel("air1"),
                     lambda: transport.progress("air1")):
            with self.assertRaises(mission.MissionError) as ctx:
                call()
            self.assertIn("MISSION", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
