"""Протокол миссий на уровне fleet/sim-контура (D3, issue #28).

Путь «миссия из браузера»: клик точек на карте -> список точек миссии
(порядок, правки/удаление/очистка) -> заливка аппарату -> выполнение ->
статус/прогресс (текущая точка, завершение).

В `src/core` сейчас нет MISSION-протокола (полный MAVLink MISSION — вне
задачи), поэтому заливка идёт через транспорт миссий `MissionTransport` —
точку расширения D3-перехода: транспорты сим-контура позже заменяются на
MAVLink MISSION (MISSION_COUNT / MISSION_ITEM / MISSION_START / MISSION_CLEAR,
прогресс — MISSION_CURRENT / MISSION_ITEM_REACHED) либо blimpnet FILE_* —
UI и бэкенд не меняются.

Исполнители миссии — ДВА, и это важно различать:

* **настоящий сим-контур** (критерий «миссия из браузера выполнена в симе»):
  `web/simrunner.py` (`SimProcessTransport`) гоняет хостовый раннер
  `sim/scenarios/mission_host.cpp` — сценарный контур сима
  (`scenario_loop::Vehicle`: control position hold -> mixer -> MotorOutput ->
  физика 6-DOF) с точками `WaypointMission`; позиции идут в сим-feed бэкенда,
  статус/прогресс — в UI.
* **кинематическая фикстура** (`SimVehicle`/`SimMissionTransport` ниже) —
  юнит-фикстура БЕЗ физики: движение по прямой к точке с потолком скорости
  (`speed_mps`). От сим-сценария взята ТОЛЬКО семантика засчёта точек:
  порядок, `current` — индекс активной точки, засчёт при расстоянии
  <= `tol_m` по всем осям (как `WaypointMission::reached`/`advance_if_reached`),
  «выполнено» после последней точки. Это НЕ position hold и НЕ динамика сима:
  профиль настоящего сима планарный (управляемы ось x + курс, см.
  `scenario_loop.hpp`) — дрейф клона от сима на критерий не влияет, потому
  что e2e-критерий исполняет настоящий сим (`tests/test_web_mission.py`).

Модель без I/O и без wall-clock: шаг фикстуры задаётся явно
(`SimVehicle.step(dt)` — детерминирован, как сценарии сима). `MissionManager`
потокобезопасна: операции сериализованы `_op_lock` (атомарные переходы
состояния), короткий `_lock` НИКОГДА не держится при вызовах транспорта
(иначе дедлок с колбэками позиций сим-процесса). Ошибки данных/состояния —
`MissionError` (400 в HTTP API).
"""

from __future__ import annotations

import abc
import math
import threading
import time

#: максимум точек миссии — ёмкость WaypointMission сима (kMaxWaypoints)
MAX_WAYPOINTS = 8

#: состояния миссии (draft — точки набраны, ещё не залиты аппарату)
MISSION_STATES = ("draft", "ready", "executing", "completed", "cancelled")

#: состояния выполнения на аппарате (прогресс от транспорта)
TRANSPORT_STATES = ("ready", "executing", "completed", "cancelled")

_POINT_KEYS = ("x", "y", "z")


class MissionError(ValueError):
    """Ошибка данных/состояния миссии (400 в HTTP API)."""


def _num(value, what: str) -> float:
    """Число -> float; bool/строки/NaN/inf -> MissionError."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise MissionError(f"{what}: ожидается число")
    out = float(value)
    if not math.isfinite(out):
        raise MissionError(f"{what}: не конечное число")
    return out


def _check_target(target) -> str:
    if not isinstance(target, str) or not target.strip():
        raise MissionError("target: непустая строка (имя аппарата)")
    return target


def parse_points(raw) -> list[dict]:
    """Список точек JSON -> [{"x": .., "y": .., "z": ..}]; мусор -> MissionError.

    Точек может быть 0 (очистка списка), но не больше `MAX_WAYPOINTS`
    (ёмкость WaypointMission сима). z необязательна (0.0 — уровень пола NED);
    x/y/z — конечные числа (метры, как LOCAL_POSITION_NED).
    """
    if not isinstance(raw, list):
        raise MissionError("points: ожидается список точек [{x, y, z}]")
    if len(raw) > MAX_WAYPOINTS:
        raise MissionError(f"points: не больше {MAX_WAYPOINTS} точек "
                           "(ёмкость WaypointMission сима)")
    out = []
    for i, item in enumerate(raw):
        what = f"points[{i}]"
        if not isinstance(item, dict):
            raise MissionError(f"{what}: ожидается объект {{x, y, z}}")
        unknown = set(item) - set(_POINT_KEYS)
        if unknown:
            raise MissionError(f"{what}: неизвестные поля {sorted(unknown)}")
        missing = {"x", "y"} - set(item)
        if missing:
            raise MissionError(f"{what}: не хватает полей {sorted(missing)}")
        out.append({"x": _num(item["x"], f"{what}.x"),
                    "y": _num(item["y"], f"{what}.y"),
                    "z": _num(item.get("z", 0.0), f"{what}.z")})
    return out


class Mission:
    """Миссия одного аппарата: точки + состояние + индекс текущей точки."""

    __slots__ = ("target", "points", "state", "current")

    def __init__(self, target: str):
        self.target = target
        self.points: list[dict] = []
        self.state = "draft"
        self.current = 0  # индекс активной точки (у completed == total)

    @property
    def total(self) -> int:
        return len(self.points)

    def snapshot(self) -> dict:
        """Состояние для API/UI: точки, статус, текущая точка (0..total)."""
        return {"target": self.target, "state": self.state,
                "current": self.current, "total": self.total,
                "points": [dict(p) for p in self.points]}


class MissionTransport(abc.ABC):
    """Транспорт миссии: заливка точек аппарату и управление выполнением.

    Семантика — как MISSION-протокол MAVLink (D3-переход):
    `upload` — заливка (MISSION_COUNT + MISSION_ITEM + MISSION_ACK),
    `start` — MISSION_START, `cancel` — MISSION_CLEAR, `progress` —
    MISSION_CURRENT / MISSION_ITEM_REACHED из телеметрии. Реализация для
    реального FC подключается вместо `SimMissionTransport` без переделки
    UI/бэкенда. Вызова, ждущие завершения потоков, быть не должно
    (`MissionManager` держит свой лок только между вызовами транспорта).
    """

    @abc.abstractmethod
    def upload(self, target: str, points: list[dict]) -> None:
        """Залить точки аппарату (полный список; прежняя миссия заменяется)."""

    @abc.abstractmethod
    def start(self, target: str) -> None:
        """Начать выполнение залитой миссии с первой точки."""

    @abc.abstractmethod
    def cancel(self, target: str) -> None:
        """Отменить выполнение (залитые точки остаются на аппарате)."""

    @abc.abstractmethod
    def progress(self, target: str) -> dict:
        """Прогресс: {"state", "current", "total"} (state — TRANSPORT_STATES)."""


class SimVehicle:
    """Кинематическая фикстура миссии (НЕ физика сима и НЕ position hold).

    Движение по прямой к текущей точке с потолком скорости `speed_mps`; от
    сим-сценария (`sim/scenarios/waypoint_mission.hpp`) взята ТОЛЬКО
    семантика засчёта: `reached` (расстояние по всем осям <= `tol_m`) и
    `advance_if_reached` (точка пройдена -> следующая, порядок как в
    `WaypointMission`); после последней точки — «completed», позиция
    замирает (фикстурный аналог удержания). Юнит-фикстура для модели
    миссий; критерий «в симе» исполняет настоящий сим (`web/simrunner.py`).
    Детерминирован: состояние — функция последовательности шагов dt.
    """

    def __init__(self, points: list[dict], position=(0.0, 0.0, 0.0),
                 speed_mps: float = 2.0, tol_m: float = 0.3):
        if not points:
            raise MissionError("миссия: не хватает точек")
        self.speed_mps = _num(speed_mps, "speed_mps")
        self.tol_m = _num(tol_m, "tol_m")
        if self.speed_mps <= 0.0:
            raise MissionError("speed_mps: больше нуля")
        if self.tol_m <= 0.0:
            raise MissionError("tol_m: больше нуля")
        self.points = [dict(p) for p in points]
        self.position = (_num(position[0], "position.x"),
                         _num(position[1], "position.y"),
                         _num(position[2], "position.z"))
        self.index = 0
        self.state = "ready"

    def start(self) -> None:
        """Начать выполнение (ready -> executing)."""
        if self.state != "ready":
            raise MissionError(f"сим-аппарат: старт только из ready (сейчас {self.state})")
        self.state = "executing"

    def cancel(self) -> None:
        """Отменить выполнение — позиция замирает (удержание)."""
        self.state = "cancelled"

    def current(self) -> dict | None:
        """Текущая точка (setpoint position hold); None — миссия пройдена."""
        return self.points[self.index] if self.index < len(self.points) else None

    def reached(self) -> bool:
        """Достигнута ли текущая точка (по всем осям <= tol_m, как в симе)."""
        wp = self.current()
        if wp is None:
            return False
        dx = wp["x"] - self.position[0]
        dy = wp["y"] - self.position[1]
        dz = wp["z"] - self.position[2]
        return dx * dx + dy * dy + dz * dz <= self.tol_m * self.tol_m

    def advance_if_reached(self) -> bool:
        """Если текущая точка достигнута — переключает на следующую (как в симе)."""
        if not self.reached():
            return False
        self.index += 1
        return True

    def step(self, dt: float) -> None:
        """Один тик position hold: движение к точке + засчёт достижения."""
        if self.state != "executing" or dt <= 0.0:
            return
        wp = self.current()
        if wp is None:
            self.state = "completed"
            return
        dx = wp["x"] - self.position[0]
        dy = wp["y"] - self.position[1]
        dz = wp["z"] - self.position[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        move = min(dist, self.speed_mps * dt)  # не быстрее speed_mps и без проскока
        if dist > 0.0:
            k = move / dist
            self.position = (self.position[0] + dx * k,
                             self.position[1] + dy * k,
                             self.position[2] + dz * k)
        if self.advance_if_reached() and self.current() is None:
            self.state = "completed"

    def progress(self) -> dict:
        return {"state": self.state,
                "current": min(self.index, len(self.points)),
                "total": len(self.points)}


class SimMissionTransport(MissionTransport):
    """Транспорт миссий на кинематической фикстуре (юнит-фикстура).

    НЕ «миссия в симе»: аппарат — `SimVehicle` (движение по прямой, без
    физики); критерий «миссия из браузера выполнена в симе» закрывает
    `web/simrunner.py` (`SimProcessTransport` -> настоящий сценарный контур).
    Фикстура нужна для юнит-тестов модели миссий и демо-фикстуры FakeBackend.

    Фикстурный аппарат (`SimVehicle`) — по одному на аппарат (target): заливка
    заводит его с текущей позиции аппарата на карте (`position_of`, иначе
    (0, 0, 0)), `start` гоняет фоновый тик-поток (`tick_hz`), позиция уходит
    в карту колбэком `on_position` (как сим-feed `/api/fleet/position`).
    Шаг потока ограничен потолком `kMaxStepS` — пауза планировщика не
    «телепортирует» аппарат.
    """

    kMaxStepS = 0.25  # потолок шага тик-потока, с

    def __init__(self, on_position=None, position_of=None,
                 speed_mps: float = 2.0, tol_m: float = 0.3,
                 tick_hz: float = 20.0):
        self.on_position = on_position    # (target, x, y, z) -> None
        self.position_of = position_of    # (target) -> (x, y, z) | None
        self.speed_mps = speed_mps
        self.tol_m = tol_m
        self.tick_hz = float(tick_hz)
        if self.tick_hz <= 0.0:
            raise MissionError("tick_hz: больше нуля")
        self._lock = threading.Lock()
        self._vehicles: dict[str, SimVehicle] = {}
        self._runners: dict[str, tuple[threading.Thread, threading.Event]] = {}

    # -- MissionTransport

    def upload(self, target: str, points: list[dict]) -> None:
        self._stop_runner(target)
        start = self.position_of(target) if self.position_of else None
        vehicle = SimVehicle(points, position=start or (0.0, 0.0, 0.0),
                             speed_mps=self.speed_mps, tol_m=self.tol_m)
        with self._lock:
            self._vehicles[target] = vehicle
        self._emit(target, vehicle)

    def start(self, target: str) -> None:
        vehicle = self._vehicle(target)
        vehicle.start()
        self._emit(target, vehicle)
        stop = threading.Event()
        thread = threading.Thread(target=self._run, args=(target, vehicle, stop),
                                  daemon=True)
        with self._lock:
            self._runners[target] = (thread, stop)
        thread.start()

    def cancel(self, target: str) -> None:
        self._stop_runner(target)
        vehicle = self._vehicle(target)
        vehicle.cancel()
        self._emit(target, vehicle)

    def progress(self, target: str) -> dict:
        return self._vehicle(target).progress()

    # -- внутреннее

    def _vehicle(self, target: str) -> SimVehicle:
        with self._lock:
            vehicle = self._vehicles.get(target)
        if vehicle is None:
            raise MissionError(f"миссия {target}: не залита на сим-аппарат")
        return vehicle

    def _stop_runner(self, target: str) -> None:
        with self._lock:
            runner = self._runners.pop(target, None)
        if runner is not None:
            thread, stop = runner
            stop.set()
            thread.join(timeout=1.0)

    def _emit(self, target: str, vehicle: SimVehicle) -> None:
        if self.on_position is not None:
            x, y, z = vehicle.position
            self.on_position(target, x, y, z)

    def _run(self, target: str, vehicle: SimVehicle,
             stop: threading.Event) -> None:
        try:
            last = time.monotonic()
            while not stop.is_set() and vehicle.state == "executing":
                now = time.monotonic()
                vehicle.step(min(now - last, self.kMaxStepS))
                last = now
                self._emit(target, vehicle)
                stop.wait(1.0 / self.tick_hz)
        finally:
            # штатное завершение: мёртвый поток в _runners не остаётся
            with self._lock:
                runner = self._runners.get(target)
                if runner is not None and runner[1] is stop:
                    del self._runners[target]


class UnsupportedMissionTransport(MissionTransport):
    """Миссии на реальном FC пока не поддерживаются (D3-переход).

    Заливка на настоящий борт требует MISSION-протокол (MAVLink или blimpnet
    FILE_*) в контуре A4–A6 — она появится здесь же, без переделки UI.
    """

    _MSG = ("миссии на реальном FC не поддерживаются: нужен MISSION-протокол "
            "(D3-переход), сейчас заливка работает только в сим-контуре")

    def upload(self, target: str, points: list[dict]) -> None:
        raise MissionError(self._MSG)

    def start(self, target: str) -> None:
        raise MissionError(self._MSG)

    def cancel(self, target: str) -> None:
        raise MissionError(self._MSG)

    def progress(self, target: str) -> dict:
        raise MissionError(self._MSG)


class MissionManager:
    """Миссии флота: точки, заливка, выполнение и прогресс (потокобезопасна).

    Одна миссия на аппарат (target — имя аппарата карты флота). Машина
    состояний: set_points -> draft -> upload -> ready -> start -> executing ->
    cancel -> cancelled / -> completed (прогресс опрашивается у транспорта).
    Атомарность переходов: операции сериализованы `_op_lock` (вызова
    транспорта включены — параллельные запросы не расходятся с транспортом);
    короткий `_lock` защищает поля и НИКОГДА не держится при вызовах
    транспорта (колбэки позиций сима берут `_lock` из своего потока).
    Изменения (заливка/старт/отмена/выполнение) копятся и читаются
    `drain_changes()` — бэкенд пишет их в журнал событий (D4).
    """

    def __init__(self, transport: MissionTransport):
        self._transport = transport
        self._op_lock = threading.Lock()  # сериализация операций (атомарность)
        self._lock = threading.Lock()     # короткий лок полей (см. выше)
        self._missions: dict[str, Mission] = {}
        self._changes: list[dict] = []

    # -- операции

    def set_points(self, target, raw) -> dict:
        """Список точек миссии (замена: правки/удаление/очистка) -> снимок."""
        target = _check_target(target)
        points = parse_points(raw)
        with self._op_lock:
            with self._lock:
                mission = self._get(target, create=True)
                self._require_not_running(mission, "правка точек")
                mission.points = points
                mission.state = "draft"
                mission.current = 0
                return mission.snapshot()

    def upload(self, target) -> dict:
        """Залить точки аппарату (заливка) -> снимок (state=ready).

        Переход атомарен: параллельная правка точек ждёт конца заливки —
        в состоянии ready точки всегда ровно те, что улетели транспорту.
        """
        target = _check_target(target)
        with self._op_lock:
            with self._lock:
                mission = self._get(target)
                self._require_not_running(mission, "заливка")
                if not mission.points:
                    raise MissionError(f"миссия {target}: нет точек для заливки")
                points = [dict(p) for p in mission.points]
            self._transport.upload(target, points)  # вне _lock (см. докстринг)
            with self._lock:
                mission.state = "ready"
                mission.current = 0
                self._changes.append(
                    {"target": target,
                     "message": f"миссия {target}: залита ({len(points)} точек)"})
                return mission.snapshot()

    def start(self, target) -> dict:
        """Начать выполнение залитой миссии -> снимок (state=executing)."""
        target = _check_target(target)
        with self._op_lock:
            with self._lock:
                mission = self._get(target)
                if mission.state != "ready":
                    raise MissionError(
                        f"миссия {target}: старт только после заливки "
                        f"(состояние: {mission.state})")
                total = mission.total
            self._transport.start(target)
            with self._lock:
                mission.state = "executing"
                self._changes.append(
                    {"target": target,
                     "message": f"миссия {target}: старт ({total} точек)"})
                return mission.snapshot()

    def cancel(self, target) -> dict:
        """Отменить выполнение/ожидание -> снимок (state=cancelled).

        Штатное завершение важнее отмены: прогресс синхронизируется до и
        после отмены — done, пришедший в момент отмены, даёт completed
        (и событие «выполнена»), а не «отменена» после «выполнена».
        """
        target = _check_target(target)
        with self._op_lock:
            with self._lock:
                mission = self._get(target)
            self._sync(mission)  # штатное завершение важнее отмены
            with self._lock:
                if mission.state not in ("ready", "executing"):
                    raise MissionError(
                        f"миссия {target}: отменять нечего "
                        f"(состояние: {mission.state})")
            self._transport.cancel(target)
            progress = self._transport.progress(target)  # вне _lock
            with self._lock:
                if mission.state == "executing" and progress["state"] == "completed":
                    mission.state = "completed"
                    mission.current = mission.total
                    self._changes.append(
                        {"target": target,
                         "message": f"миссия {target}: выполнена "
                                    f"({mission.total}/{mission.total} точек)"})
                elif mission.state in ("ready", "executing"):
                    mission.state = "cancelled"
                    self._changes.append(
                        {"target": target,
                         "message": f"миссия {target}: отменена "
                                    f"(точка {mission.current}/{mission.total})"})
                return mission.snapshot()

    # -- снимок и изменения

    def snapshot(self) -> list[dict]:
        """Снимки всех миссий (по имени аппарата), с прогрессом от транспорта."""
        with self._op_lock:
            with self._lock:
                missions = sorted(self._missions.values(),
                                  key=lambda m: m.target)
            for mission in missions:
                self._sync(mission)
            with self._lock:
                return [m.snapshot() for m in missions]

    def owns(self, target: str) -> bool:
        """Владеет ли миссия позицией аппарата (залита — сим-аппарат ведёт трек)."""
        with self._lock:
            mission = self._missions.get(target)
            return mission is not None and mission.state != "draft"

    def drain_changes(self) -> list[dict]:
        """Накопленные изменения (заливка/старт/отмена/выполнение) с прошлого
        вызова: [{"target", "message"}] — для журнала событий (D4)."""
        with self._lock:
            out = self._changes
            self._changes = []
        return out

    # -- внутреннее

    def _get(self, target: str, create: bool = False) -> Mission:
        mission = self._missions.get(target)
        if mission is None:
            if not create:
                raise MissionError(
                    f"миссия {target}: не задана — добавьте точки")
            mission = self._missions[target] = Mission(target)
        return mission

    @staticmethod
    def _require_not_running(mission: Mission, what: str) -> None:
        if mission.state == "executing":
            raise MissionError(
                f"миссия {mission.target}: выполняется — {what} только после отмены")

    def _sync(self, mission: Mission) -> None:
        """Прогресс с аппарата -> состояние миссии (события выполнения).

        Вызывать под `_op_lock` (операции сериализованы); вызов транспорта —
        вне короткого `_lock`.
        """
        if mission.state != "executing":
            return
        progress = self._transport.progress(mission.target)
        with self._lock:
            if mission.state != "executing":
                return
            mission.current = min(progress["current"], mission.total)
            if progress["state"] == "completed":
                mission.state = "completed"
                mission.current = mission.total
                self._changes.append(
                    {"target": mission.target,
                     "message": f"миссия {mission.target}: выполнена "
                                f"({mission.total}/{mission.total} точек)"})
            elif progress["state"] == "cancelled":
                mission.state = "cancelled"
                self._changes.append(
                    {"target": mission.target,
                     "message": f"миссия {mission.target}: отменена аппаратом"})
