"""Тесты моделей D4 (issue #29): web/sysid.py (реестр SysID) и web/eventlog.py.

Реестр SysID: агрегация наблюдений из нескольких источников в одну запись,
статусы «жив/нет данных» (stale_after), последние данные телеметрии, явная
привязка к аппарату карты (роли живут в FleetMap и НЕ дублируются).
Журнал событий: накопление, лимит длины (dropped), порядок seq, таймстампы
из инжектируемых часов (FakeClock — без wall-clock в логике).
"""

import _ctx  # noqa: F401
import unittest

from web import eventlog
from web import sysid


class FakeClock:
    """Детерминированное время (инъекция now=)."""

    def __init__(self, t: float = 100.0):
        self.t = t

    def __call__(self) -> float:
        return self.t


# ================================================================ реестр SysID


class TestSysIdRegistry(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.reg = sysid.SysIdRegistry(stale_after=5.0, now=self.clock)

    def test_sight_creates_entry_and_change(self):
        self.reg.sight(42, "gnd")
        snap = self.reg.snapshot()
        self.assertEqual(snap["stale_after"], 5.0)
        self.assertEqual(len(snap["sysids"]), 1)
        entry = snap["sysids"][0]
        self.assertEqual(entry["sysid"], 42)
        self.assertEqual(entry["status"], "alive")
        self.assertEqual(entry["age"], 0.0)
        self.assertEqual(entry["sources"], ["gnd"])
        self.assertIsNone(entry["name"])
        self.assertEqual(entry["last_data"], {})
        changes = self.reg.drain_changes()
        self.assertEqual(changes, [{"kind": "status", "sysid": 42,
                                    "from": None, "to": "alive",
                                    "source": "gnd"}])
        self.assertEqual(self.reg.drain_changes(), [])  # повторно — пусто

    def test_repeat_sight_no_new_change(self):
        self.reg.sight(42, "gnd")
        self.reg.drain_changes()
        self.reg.sight(42, "gnd")
        self.assertEqual(self.reg.drain_changes(), [])  # появление уже было

    def test_aggregation_by_sources(self):
        self.reg.sight(42, "gnd")
        self.reg.sight(42, "bridge", data={"HEARTBEAT": {"type": 2}})
        self.reg.sight(42, "gnd", data={"ATTITUDE": {"yaw": 0.5}})
        snap = self.reg.snapshot()
        self.assertEqual(len(snap["sysids"]), 1)  # одна запись, не три
        entry = snap["sysids"][0]
        self.assertEqual(entry["sources"], ["bridge", "gnd"])  # отсортированы
        self.assertEqual(entry["msgs"], {"ATTITUDE": 1, "HEARTBEAT": 1})
        self.assertEqual(entry["last_data"],
                         {"ATTITUDE": {"yaw": 0.5}, "HEARTBEAT": {"type": 2}})
        self.assertEqual(len(self.reg.drain_changes()), 1)  # одно появление

    def test_last_data_updates_and_counts(self):
        self.reg.sight(1, "gnd", data={"HEARTBEAT": {"type": 2}})
        self.clock.t += 0.2
        self.reg.sight(1, "gnd", data={"HEARTBEAT": {"type": 3}})
        entry = self.reg.snapshot()["sysids"][0]
        self.assertEqual(entry["last_data"], {"HEARTBEAT": {"type": 3}})
        self.assertEqual(entry["msgs"], {"HEARTBEAT": 2})

    def test_status_alive_stale_alive(self):
        self.reg.sight(42, "gnd")
        self.clock.t += 3.0  # ещё свежий (stale_after=5)
        self.assertEqual(self.reg.snapshot()["sysids"][0]["status"], "alive")
        self.clock.t += 3.0  # 6 с > 5 с — «нет данных»
        entry = self.reg.snapshot()["sysids"][0]
        self.assertEqual(entry["status"], "no_data")
        self.assertEqual(entry["age"], 6.0)
        self.reg.sight(42, "gnd")  # восстановление
        entry = self.reg.snapshot()["sysids"][0]
        self.assertEqual(entry["status"], "alive")
        self.assertEqual(entry["age"], 0.0)

    def test_name_first_wins_and_bind_overrides(self):
        self.reg.sight(1, "gnd", name="air1")
        self.reg.sight(1, "gnd", name="air2")  # первая привязка не затирается
        self.assertEqual(self.reg.snapshot()["sysids"][0]["name"], "air1")
        self.reg.bind(1, "air2")  # явное переопределение
        self.assertEqual(self.reg.snapshot()["sysids"][0]["name"], "air2")
        self.reg.bind(1, None)  # снять привязку
        self.assertIsNone(self.reg.snapshot()["sysids"][0]["name"])
        self.reg.bind(1, "air1")
        self.reg.bind(1, "")  # "" тоже снимает
        self.assertIsNone(self.reg.snapshot()["sysids"][0]["name"])

    def test_bind_creates_entry_without_data(self):
        self.reg.bind(9, "probe")
        entry = self.reg.snapshot()["sysids"][0]
        self.assertEqual(entry["sysid"], 9)
        self.assertEqual(entry["name"], "probe")
        self.assertEqual(entry["status"], "no_data")  # данных ещё нет
        self.assertIsNone(entry["age"])
        self.assertEqual(entry["sources"], [])
        self.assertEqual(self.reg.drain_changes(), [])  # не «полученный статус»
        self.reg.sight(9, "bridge")  # первые данные -> появление
        changes = self.reg.drain_changes()
        self.assertEqual([c["sysid"] for c in changes], [9])

    def test_snapshot_sorted_by_sysid(self):
        for sid in (200, 7, 42):
            self.reg.sight(sid, "gnd")
        sysids = [e["sysid"] for e in self.reg.snapshot()["sysids"]]
        self.assertEqual(sysids, [7, 42, 200])

    def test_sight_validation(self):
        for args in [(True, "gnd"), ("7", "gnd"), (2.5, "gnd"), (300, "gnd"),
                     (-1, "gnd"), (0, "gnd"), (None, "gnd"), (1, ""), (1, None),
                     (1, 5), (1, "gnd", " " * 3), (1, "gnd", 42)]:
            with self.assertRaises(sysid.SysIdError, msg=args):
                self.reg.sight(*args)
        for data in ["мусор", {"HEARTBEAT": 1}, {1: {}}, {"": {}}]:
            with self.assertRaises(sysid.SysIdError, msg=data):
                self.reg.sight(1, "gnd", data=data)

    def test_sysid_int_float_converted(self):
        self.reg.sight(7.0, "gnd")  # JSON: 7.0 -> 7
        self.assertEqual(self.reg.snapshot()["sysids"][0]["sysid"], 7)

    def test_bind_validation(self):
        for args in [(300, "air1"), (0, "air1"), (True, "air1"), (1, 42),
                     (1, " ")]:
            with self.assertRaises(sysid.SysIdError, msg=args):
                self.reg.bind(*args)

    def test_stale_after_validation(self):
        for bad in (True, "5", float("nan"), float("inf")):
            with self.assertRaises(sysid.SysIdError, msg=bad):
                sysid.SysIdRegistry(stale_after=bad)


# ================================================================ журнал событий


class TestEventLog(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.log = eventlog.EventLog(limit=10, now=self.clock)

    def test_add_and_order(self):
        self.log.add("role", "роль air1: нет данных → ACTIVE", "air1")
        self.clock.t += 0.5
        self.log.add("command", "консоль: discover gnd")
        self.clock.t += 0.25
        self.log.add("link", "потеря связи: air1 (нет данных)", "air1")
        snap = self.log.snapshot()
        self.assertEqual(snap["after"], 3)
        self.assertEqual(snap["dropped"], 0)
        self.assertEqual(snap["limit"], 10)
        events = snap["events"]
        self.assertEqual([e["seq"] for e in events], [1, 2, 3])  # порядок
        self.assertEqual([e["kind"] for e in events],
                         ["role", "command", "link"])
        self.assertEqual([e["t"] for e in events], [100.0, 100.5, 100.75])
        self.assertEqual(events[0]["target"], "air1")
        self.assertIsNone(events[1]["target"])
        self.assertEqual(events[2]["message"], "потеря связи: air1 (нет данных)")

    def test_snapshot_after_incremental(self):
        for i in range(3):
            self.log.add("command", f"команда {i}")
        self.assertEqual([e["seq"] for e in self.log.snapshot(1)["events"]],
                         [2, 3])
        self.assertEqual(self.log.snapshot(3)["events"], [])  # всё прочитано
        self.assertEqual(self.log.snapshot(3)["after"], 3)
        self.assertFalse(self.log.snapshot(3)["reset"])
        self.assertFalse(self.log.snapshot(0)["reset"])  # штатные курсы без reset

    def test_snapshot_stale_cursor_resyncs(self):
        """Регресс MAJOR-1: курсор чужого запуска -> reset и журнал с нуля
        ОДНИМ ответом (восстановление без перечитываний/петель)."""
        for i in range(3):
            self.log.add("command", f"событие {i}")
        snap = self.log.snapshot(999)  # после рестарта seq < старого курсора
        self.assertTrue(snap["reset"])
        self.assertEqual([e["seq"] for e in snap["events"]], [1, 2, 3])
        self.assertEqual(snap["after"], 3)  # новый курсор уже в ответе
        # с новым курсором — штатное чтение, повторного reset нет
        snap = self.log.snapshot(snap["after"])
        self.assertFalse(snap["reset"])
        self.assertEqual(snap["events"], [])

    def test_stale_cursor_on_empty_log(self):
        # рестарт при пустом журнале: reset и пустой список — тоже без петель
        snap = self.log.snapshot(42)
        self.assertTrue(snap["reset"])
        self.assertEqual(snap["events"], [])
        self.assertEqual(snap["after"], 0)

    def test_limit_trims_oldest(self):
        log = eventlog.EventLog(limit=3, now=self.clock)
        for i in range(5):
            log.add("command", f"событие {i}")
        snap = log.snapshot()
        self.assertEqual([e["message"] for e in snap["events"]],
                         ["событие 2", "событие 3", "событие 4"])
        self.assertEqual(snap["dropped"], 2)  # 0 и 1 отброшены
        self.assertEqual(snap["after"], 5)    # seq не сбрасываются

    def test_set_limit_trims_existing(self):
        for i in range(4):
            self.log.add("command", f"событие {i}")
        self.log.set_limit(2)
        snap = self.log.snapshot()
        self.assertEqual(len(snap["events"]), 2)
        self.assertEqual(snap["dropped"], 2)
        self.assertEqual(snap["limit"], 2)

    def test_add_returns_event_copy(self):
        event = self.log.add("status", "получен статус: air1 — alive", "air1")
        self.assertEqual(event["seq"], 1)
        self.assertEqual(event["kind"], "status")
        self.assertEqual(event["t"], 100.0)

    def test_add_validation(self):
        for args in [("nuke", "msg"), (None, "msg"), ("role", ""), ("role", " "),
                     ("role", 5), ("role", "msg", " "), ("role", "msg", 5)]:
            with self.assertRaises(eventlog.EventLogError, msg=args):
                self.log.add(*args)

    def test_snapshot_after_validation(self):
        for bad in (-1, "0", 2.5, True):
            with self.assertRaises(eventlog.EventLogError, msg=bad):
                self.log.snapshot(bad)

    def test_limit_validation(self):
        for bad in (0, -1, 2.5, "10", True, eventlog.MAX_LIMIT + 1):
            with self.assertRaises(eventlog.EventLogError, msg=bad):
                eventlog.EventLog(limit=bad)
            with self.assertRaises(eventlog.EventLogError, msg=bad):
                self.log.set_limit(bad)
        eventlog.EventLog(limit=eventlog.MAX_LIMIT)  # граница ок


if __name__ == "__main__":
    unittest.main()
