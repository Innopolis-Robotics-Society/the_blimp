"""Мост e2e «миссия из браузера» к НАСТОЯЩЕМУ сим-контуру (D3, issue #28).

Движок — хостовая программа `mission_host` (sim/scenarios/mission_host.cpp):
она собирается из ТЕХ ЖЕ исходников, что и сценарный контур сима
(`sim/scenarios/scenario_loop.cpp` + `sim/physics/physics.cpp` + модули
`src/core`), поэтому миссию исполняет настоящий `scenario_loop::Vehicle` +
`WaypointMission` (control position hold -> mixer -> MotorOutput -> физика
6-DOF), а не Python-модель. Кинематическая фикстура `web/mission.py`
(SimVehicle/SimMissionTransport) остаётся юнит-фикстурой; критерий «миссия
из браузера выполнена в симе» закрывается этим модулем.

Сборка выполняется лениво (кэшируется, пересборка при изменении исходников) —
по прецеденту `tools/hil/replay.py`; компилятор — $CXX либо c++/g++/clang++.
Сторонних зависимостей нет.

Транспорт `SimProcessTransport` (MissionTransport) отдаёт точки в процесс сима
и читает позиции/прогресс (протокол — см. mission_host.cpp):

  * `upload`  -> `origin` (текущая позиция аппарата на карте, position_of) +
                 `mission <точки>` — заливка точек аппарату;
  * `start`   -> `run <max_steps> <hold_steps>` — выполнение на сценарном
                 контуре (смена setpoint'ов position hold по точкам
                 WaypointMission, засчёт advance_if_reached);
  * позиции   -> колбэк `on_position` — в существующий сим-feed бэкенда
                 (`/api/fleet/position` / `fleet_report`);
  * прогресс  -> строки `wp`/`done` — текущая точка и «выполнено» в UI/API;
  * `cancel`  -> остановка процесса (отмена прогона).
"""

from __future__ import annotations

import contextlib
import functools
import os
import queue
import shutil
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

from web import mission as mission_mod

#: каталог firmware/ (…/firmware/tools/fleet/web/simrunner.py -> parents[3])
FIRMWARE_DIR = Path(__file__).resolve().parents[3]

#: исходники движка: ядро прошивки + сценарный контур сима (как у blimp_sim)
ENGINE_SOURCES = (
    "src/core/control/control.cpp",
    "src/core/estimator/estimator.cpp",
    "src/core/failsafe/failsafe.cpp",
    "src/core/mixer/mixer.cpp",
    "src/core/motors/motor_output.cpp",
    "src/core/rc/crsf.cpp",
    "sim/physics/physics.cpp",
    "sim/scenarios/scenario_loop.cpp",
)
RUNNER_SRC = FIRMWARE_DIR / "sim" / "scenarios" / "mission_host.cpp"
RUNNER_NAME = "mission_host"


class SimRunnerError(RuntimeError):
    """Ошибка моста сима (сборка раннера, протокол обмена с процессом)."""


class RunnerNotFoundError(SimRunnerError):
    """Не найден компилятор C++ для сборки сим-раннера mission_host."""


def _mission_errors(fn):
    """SimRunnerError -> MissionError (контракт MissionTransport, 400 в API)."""
    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        try:
            return fn(*args, **kwargs)
        except SimRunnerError as e:
            raise mission_mod.MissionError(str(e)) from e
    return wrapper


def find_compiler() -> str | None:
    """Компилятор C++: $CXX либо c++/g++/clang++ из PATH; None — не найден."""
    cxx = os.environ.get("CXX")
    if cxx:
        return cxx
    for name in ("c++", "g++", "clang++"):
        found = shutil.which(name)
        if found:
            return found
    return None


def _cache_dir() -> Path:
    """Каталог кэша раннера: $BLIMP_SIM_CACHE либо ~/.cache/the_blimp/sim."""
    env = os.environ.get("BLIMP_SIM_CACHE")
    if env:
        return Path(env)
    return Path.home() / ".cache" / "the_blimp" / "sim"


def build_runner(cache_dir: str | Path | None = None,
                 compiler: str | None = None, force: bool = False) -> Path:
    """Собирает (или берёт из кэша) сим-раннер `mission_host`; путь к нему.

    Пересборка — если бинарник отсутствует либо старее любого исходника
    (сломанный сим/сценарий -> ошибка сборки -> e2e красный). Нет компилятора —
    RunnerNotFoundError; ошибка сборки — SimRunnerError.
    """
    out_dir = Path(cache_dir) if cache_dir is not None else _cache_dir()
    out = out_dir / RUNNER_NAME
    sources = [RUNNER_SRC] + [FIRMWARE_DIR / s for s in ENGINE_SOURCES]
    # заголовки тоже отслеживаем: сломанный сим в .hpp обязан пересобрать раннер
    # (иначе e2e зелёный на устаревшем бинарнике — проверено на опыте)
    headers = ([p for p in (FIRMWARE_DIR / "src").rglob("*")
                if p.suffix in (".h", ".hpp")]
               + [p for p in (FIRMWARE_DIR / "sim").rglob("*.hpp")])
    newest = max(s.stat().st_mtime for s in sources + headers)
    if not force and out.exists() and out.stat().st_mtime >= newest:
        return out

    cxx = compiler if compiler is not None else find_compiler()
    if cxx is None:
        raise RunnerNotFoundError(
            "не найден компилятор C++ (нужен c++/g++/clang++ либо $CXX) — "
            "e2e «в симе» недоступен")

    out_dir.mkdir(parents=True, exist_ok=True)
    cmd = [cxx, "-std=c++20", "-O2", "-Wall",
           "-I", str(FIRMWARE_DIR / "src"),
           "-I", str(FIRMWARE_DIR),
           *map(str, sources), "-o", str(out)]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True)
    except FileNotFoundError:
        raise RunnerNotFoundError(
            f"не удалось запустить компилятор {cxx!r}") from None
    if proc.returncode != 0:
        raise SimRunnerError(
            f"сборка сим-раннера mission_host не удалась ({cxx}):\n{proc.stderr}")
    return out


class SimRunner:
    """Процесс mission_host: протокол строк stdin/stdout (потокобезопасен).

    Читательский поток разбирает stdout: позиции -> `on_position(x, y, z)`,
    `wp`/`done` -> состояние прогресса, подтверждения `ok ...` -> очередь
    (load/run ждут свои ответы). Последние строки — в `tail()` (диагностика
    ошибок в тестах). Прогресс: ready -> executing -> completed; timeout
    (`max_steps` исчерпан, сим «не долетел») состояние не меняет — флаг
    `timed_out` и `tail()` остаются для диагностики.
    """

    def __init__(self, binary, on_position=None, expect_timeout_s: float = 30.0):
        self.on_position = on_position
        self.expect_timeout_s = expect_timeout_s
        self._lines: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        self._state = {"state": "ready", "current": 0, "total": 0}
        self._recent: deque = deque(maxlen=12)
        self.timed_out = False
        self._proc = subprocess.Popen(
            [str(binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            text=True, bufsize=1)
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    # -- протокол

    def load(self, origin, points: list[dict]) -> int:
        """Заливка точек (полная замена); origin — (x, y, z) либо None."""
        if origin is not None:
            self._send("origin %.6f %.6f %.6f" % tuple(origin))
            self._expect("ok origin")
        self._send("mission " + " ".join(
            f"{p['x']:.6f} {p['y']:.6f} {p['z']:.6f}" for p in points))
        line = self._expect("ok mission")
        total = int(line.split()[2])
        with self._lock:
            self._state = {"state": "ready", "current": 0, "total": total}
        return total

    def run(self, max_steps: int, hold_steps: int) -> None:
        """Начать выполнение (run): тело прогона гоняет сам сим-процесс."""
        with self._lock:
            if self._state["state"] != "ready":
                raise SimRunnerError(
                    f"сим-раннер: run не из ready (сейчас {self._state['state']})")
            self._state["state"] = "executing"
        try:
            self._send(f"run {int(max_steps)} {int(hold_steps)}")
            self._expect("ok run")
        except SimRunnerError:
            with self._lock:
                if self._state["state"] == "executing":
                    self._state["state"] = "ready"
            raise

    def progress(self) -> dict:
        with self._lock:
            return dict(self._state)

    def tail(self) -> str:
        """Последние строки вывода раннера (для сообщений об ошибках)."""
        with self._lock:
            return " | ".join(self._recent)

    def dead(self) -> bool:
        return self._proc.poll() is not None

    def close(self) -> None:
        """Остановить процесс (отмена/уборка); штатное завершение сохраняется."""
        with self._lock:
            if self._state["state"] in ("ready", "executing"):
                self._state["state"] = "cancelled"
        if self._proc.poll() is None:
            with contextlib.suppress(SimRunnerError, OSError):
                self._send("quit")
            try:
                self._proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                with contextlib.suppress(subprocess.TimeoutExpired):
                    self._proc.wait(timeout=1.0)
        self._reader.join(timeout=2.0)
        # трубы закрываем явно — иначе ResourceWarning «unclosed file»
        for pipe in (self._proc.stdin, self._proc.stdout):
            with contextlib.suppress(OSError, ValueError):
                pipe.close()

    # -- внутреннее

    def _send(self, line: str) -> None:
        try:
            self._proc.stdin.write(line + "\n")
            self._proc.stdin.flush()
        except (OSError, ValueError) as e:
            raise SimRunnerError(f"сим-раннер недоступен ({e}); {self.tail()}") from e

    def _expect(self, prefix: str) -> str:
        """Дождаться строки-подтверждения; err/срыв процесса -> SimRunnerError."""
        deadline = time.monotonic() + self.expect_timeout_s
        while True:
            wait = max(deadline - time.monotonic(), 0.01)
            try:
                line = self._lines.get(timeout=wait)
            except queue.Empty:
                raise SimRunnerError(
                    f"сим-раннер: нет ответа {prefix!r}; {self.tail()}") from None
            if line is None:
                raise SimRunnerError(
                    f"сим-раннер завершился (код {self._proc.returncode}), "
                    f"ждали {prefix!r}; {self.tail()}")
            if line.startswith("err"):
                raise SimRunnerError(f"сим-раннер: {line}")
            if line.startswith(prefix):
                return line

    def _read_loop(self) -> None:
        try:
            for line in self._proc.stdout:
                line = line.strip()
                if not line:
                    continue
                self._handle(line)
                self._lines.put(line)
        finally:
            self._lines.put(None)  # EOF: процесс завершился

    def _handle(self, line: str) -> None:
        cells = line.split()
        with self._lock:
            self._recent.append(line)
        if cells[0] == "pos" and len(cells) == 4:
            if self.on_position is not None:
                self.on_position(*(float(c) for c in cells[1:]))
        elif cells[0] == "wp" and len(cells) == 5:
            # точка засчитана: позиция — точный образец «прошли точку» для карты
            if self.on_position is not None:
                self.on_position(*(float(c) for c in cells[2:]))
            with self._lock:
                if self._state["state"] == "executing":
                    self._state["current"] = int(cells[1])
        elif cells[0] == "done" and len(cells) == 3:
            with self._lock:
                if self._state["state"] == "executing":
                    self._state = {"state": "completed",
                                   "current": int(cells[2]),
                                   "total": int(cells[2])}
        elif cells[0] == "timeout" and len(cells) == 3:
            with self._lock:
                self.timed_out = True
                if self._state["state"] == "executing":
                    self._state["current"] = int(cells[1])


class SimProcessTransport(mission_mod.MissionTransport):
    """Миссии исполняет НАСТОЯЩИЙ сим-контур (mission_host) — e2e «в симе».

    Каждому аппарату — свой процесс mission_host (scenario_loop::Vehicle +
    WaypointMission + физика 6-DOF). Стартовая позиция — текущая позиция
    аппарата на карте (`position_of`), позиции хода миссии уходят в карту
    колбэком `on_position` (сим-feed бэкенда). Отмена — остановка процесса;
    повторная заливка поднимает новый процесс.
    """

    def __init__(self, binary=None, on_position=None, position_of=None,
                 max_steps: int = 12000, hold_steps: int = 2000,
                 expect_timeout_s: float = 30.0):
        self.binary = Path(binary) if binary is not None else None
        self.on_position = on_position    # (target, x, y, z) -> None
        self.position_of = position_of    # (target) -> (x, y, z) | None
        self.max_steps = max_steps
        self.hold_steps = hold_steps
        self.expect_timeout_s = expect_timeout_s
        self._lock = threading.Lock()
        self._runners: dict[str, SimRunner] = {}

    # -- MissionTransport

    @_mission_errors
    def upload(self, target: str, points: list[dict]) -> None:
        runner = self._runner(target, create=True)
        origin = self.position_of(target) if self.position_of else None
        runner.load(origin, points)

    @_mission_errors
    def start(self, target: str) -> None:
        self._runner(target).run(self.max_steps, self.hold_steps)

    def cancel(self, target: str) -> None:
        with self._lock:
            runner = self._runners.get(target)
        if runner is not None:
            runner.close()

    def progress(self, target: str) -> dict:
        return self._runner(target).progress()

    # -- внутреннее

    def close(self) -> None:
        """Остановить все процессы (уборка в tearDown тестов)."""
        with self._lock:
            runners = list(self._runners.items())
        for _target, runner in runners:
            runner.close()

    def _runner(self, target: str, create: bool = False) -> SimRunner:
        with self._lock:
            runner = self._runners.get(target)
        # без create — процесс как есть (прогресс/старт живут с его состоянием);
        # с create — переиспользуем живой, умерший заменяем новым.
        if runner is not None and (not create or not runner.dead()):
            return runner
        if not create:
            raise mission_mod.MissionError(f"миссия {target}: не залита на сим-аппарат")
        binary = self.binary if self.binary is not None else build_runner()
        wrapped = (lambda x, y, z: self.on_position(target, x, y, z)
                   if self.on_position is not None else None)
        try:
            runner = SimRunner(binary, on_position=wrapped,
                               expect_timeout_s=self.expect_timeout_s)
        except OSError as e:
            raise SimRunnerError(f"не удалось запустить {binary}: {e}") from e
        with self._lock:
            self._runners[target] = runner
        return runner
