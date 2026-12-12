"""Тесты моста к симу (web/simrunner.py): протокол mission_host и транспорт.

Юнит-тесты моста на стабе раннера (маленький скрипт, говорящий тем же
протоколом строк stdin/stdout — см. sim/scenarios/mission_host.cpp):
заливка/старт/прогресс/отмена/ошибки протокола. НАСТОЯЩИЙ сим-контур
(scenario_loop::Vehicle + WaypointMission) гоняет e2e в
tests/test_web_mission.py (TestMissionRealSimE2E).
"""

import _ctx  # noqa: F401
import os
import stat
import tempfile
import time
import unittest
from pathlib import Path

from web import mission
from web import simrunner

#: стаб: мгновенно «выполняет» миссию из 2 точек (шлёт wp/pos/done/end)
STUB_OK = """#!/usr/bin/env python3
import os, sys
log = os.environ.get("STUB_LOG")
f = open(log, "a") if log else None
for line in sys.stdin:
    line = line.strip()
    if f:
        f.write(line + "\\n")
        f.flush()
    parts = line.split()
    if not parts:
        continue
    cmd = parts[0]
    if cmd == "origin":
        print("ok origin", flush=True)
    elif cmd == "mission":
        print("ok mission %d" % (len(parts[1:]) // 3), flush=True)
    elif cmd == "run":
        print("ok run", flush=True)
        print("wp 1 1.0 0.0 0.0", flush=True)
        print("pos 1.5 0.0 0.0", flush=True)
        print("wp 2 2.0 0.0 0.0", flush=True)
        print("done 2 2", flush=True)
        print("end 2 2", flush=True)
    elif cmd == "quit":
        break
"""

#: стаб: после ok run «висит» (миссия не выполняется) — для отмены
STUB_HANG = """#!/usr/bin/env python3
import sys, time
for line in sys.stdin:
    parts = line.split()
    if not parts:
        continue
    if parts[0] == "mission":
        print("ok mission %d" % (len(parts[1:]) // 3), flush=True)
    elif parts[0] == "run":
        print("ok run", flush=True)
        time.sleep(60)
    elif parts[0] == "quit":
        break
"""

#: стаб: заливка отвергается (ошибка протокола)
STUB_ERR = """#!/usr/bin/env python3
import sys
for line in sys.stdin:
    print("err mission: стаб отвергает всё", flush=True)
"""


def write_stub(text: str) -> Path:
    stub = Path(tempfile.mkdtemp(prefix="mission_stub_")) / "stub_runner.py"
    stub.write_text(text)
    stub.chmod(stub.stat().st_mode | stat.S_IXUSR)
    return stub


def wait_state(transport, target, states, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        progress = transport.progress(target)
        if progress["state"] in states:
            return progress
        time.sleep(0.01)
    raise AssertionError(f"прогресс {target} не дошёл до {states}")


class TestSimRunnerProtocol(unittest.TestCase):
    """SimRunner + SimProcessTransport на стабе протокола mission_host."""

    def test_upload_run_completes_and_feeds_positions(self):
        log = Path(tempfile.mkdtemp(prefix="mission_stub_")) / "commands.log"
        os.environ["STUB_LOG"] = str(log)
        try:
            positions = []
            transport = simrunner.SimProcessTransport(
                binary=write_stub(STUB_OK),
                on_position=lambda t, x, y, z: positions.append((t, x, y, z)),
                position_of=lambda t: (0.5, 1.0, -1.0))
            self.addCleanup(transport.close)
            points = [{"x": 1.0, "y": 0.0, "z": 0.0},
                      {"x": 2.0, "y": 0.0, "z": 0.0}]
            transport.upload("sim1", points)
            self.assertEqual(transport.progress("sim1"),
                             {"state": "ready", "current": 0, "total": 2})
            transport.start("sim1")
            progress = wait_state(transport, "sim1", ("completed",))
            self.assertEqual(progress,
                             {"state": "completed", "current": 2, "total": 2})
            # позиции (pos + wp) ушли в карту с именем аппарата
            self.assertEqual(positions, [
                ("sim1", 1.0, 0.0, 0.0),
                ("sim1", 1.5, 0.0, 0.0),
                ("sim1", 2.0, 0.0, 0.0)])
            # протокол: origin (позиция с карты), точки, запуск — по порядку
            commands = log.read_text().splitlines()
            self.assertEqual(commands[0], "origin 0.500000 1.000000 -1.000000")
            self.assertEqual(commands[1], "mission 1.000000 0.000000 0.000000 "
                                          "2.000000 0.000000 0.000000")
            self.assertEqual(commands[2], "run 12000 2000")
        finally:
            os.environ.pop("STUB_LOG", None)

    def test_cancel_stops_runner_and_marks_cancelled(self):
        transport = simrunner.SimProcessTransport(binary=write_stub(STUB_HANG))
        self.addCleanup(transport.close)
        transport.upload("sim1", [{"x": 50.0, "y": 0.0, "z": 0.0}])
        transport.start("sim1")
        self.assertEqual(transport.progress("sim1")["state"], "executing")
        transport.cancel("sim1")
        self.assertEqual(transport.progress("sim1")["state"], "cancelled")

    def test_upload_respawns_runner_after_cancel(self):
        transport = simrunner.SimProcessTransport(binary=write_stub(STUB_OK))
        self.addCleanup(transport.close)
        transport.upload("sim1", [{"x": 1.0, "y": 0.0, "z": 0.0}])
        first = transport._runners["sim1"]
        transport.cancel("sim1")
        transport.upload("sim1", [{"x": 2.0, "y": 0.0, "z": 0.0}])
        self.assertIsNot(transport._runners["sim1"], first)  # новый процесс
        self.assertEqual(transport.progress("sim1"),
                         {"state": "ready", "current": 0, "total": 1})

    def test_protocol_error_becomes_mission_error(self):
        transport = simrunner.SimProcessTransport(binary=write_stub(STUB_ERR))
        self.addCleanup(transport.close)
        with self.assertRaises(mission.MissionError) as ctx:
            transport.upload("sim1", [{"x": 0.0, "y": 0.0, "z": 0.0}])
        self.assertIn("отвергает", str(ctx.exception))

    def test_progress_unknown_target_rejected(self):
        transport = simrunner.SimProcessTransport(binary=write_stub(STUB_OK))
        self.addCleanup(transport.close)
        with self.assertRaises(mission.MissionError):
            transport.progress("нет такого")
        with self.assertRaises(mission.MissionError):
            transport.start("нет такого")

    def test_stale_process_state_survives_for_progress(self):
        """Умерший процесс не теряет финальный прогресс (диагностика)."""
        transport = simrunner.SimProcessTransport(binary=write_stub(STUB_OK))
        self.addCleanup(transport.close)
        transport.upload("sim1", [{"x": 1.0, "y": 0.0, "z": 0.0}])
        transport.start("sim1")
        wait_state(transport, "sim1", ("completed",))
        transport.cancel("sim1")  # штатное завершение сохраняется
        self.assertEqual(transport.progress("sim1")["state"], "completed")


if __name__ == "__main__":
    unittest.main()
