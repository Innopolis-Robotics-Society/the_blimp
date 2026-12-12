"""Модель «карта флота»: якоря UWB, треки аппаратов, статусы и роли.

Чистая логика без I/O для вида «карта флота» (D2, issue #27):

* система координат — как в телеметрии LOCAL_POSITION_NED: x/y — плоскость
  зала в метрах, z — высота (вниз по NED); масштаб и сетку считает клиент;
* треки — история позиций каждого аппарата с ограничением длины;
* статус: «жив» (есть свежие позиции) / «нет данных» (позиций нет или они
  старше stale_after) — без выдумывания;
* роль ACTIVE/STANDBY — назначает земля (дашборд, software-plan §3.6);
  None — роль не назначена («нет данных»);
* изменения (роли, переходы статуса «жив ↔ нет данных» = потеря/
  восстановление связи) копятся отдельно и читаются drain_changes() —
  бэкенд пишет их в журнал событий (D4).

UWB-инфраструктура сейчас вне работ: якоря — только модель данных и
отображение (конфигурация — через API карты, см. backend.fleet_configure).
"""

from __future__ import annotations

import math
import threading
import time

#: допустимые роли аппаратов (software-plan §3.6); None — не назначена
ROLES = ("ACTIVE", "STANDBY")

DEFAULT_TRACK_LIMIT = 300
MAX_TRACK_LIMIT = 10_000
DEFAULT_STALE_AFTER = 5.0

_HALL_KEYS = ("x_min", "x_max", "y_min", "y_max")
_ANCHOR_KEYS = ("id", "x", "y", "z")


class FleetMapError(ValueError):
    """Ошибка данных/конфигурации карты флота (400 в HTTP API)."""


def _num(value, what: str) -> float:
    """Число -> float; bool/строки/NaN/inf -> FleetMapError."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise FleetMapError(f"{what}: ожидается число")
    out = float(value)
    if not math.isfinite(out):
        raise FleetMapError(f"{what}: не конечное число")
    return out


def _round(value: float) -> float:
    """Координаты/время в JSON — миллиметры/миллисекунды достаточно."""
    return round(value, 3)


class _Vehicle:
    """Аппарат на карте: трек позиций + роль (None — «нет данных»)."""

    __slots__ = ("name", "track", "role", "pub_status")

    def __init__(self, name: str):
        self.name = name
        self.track: list[tuple[float, float, float, float]] = []  # (x, y, z, t)
        self.role: str | None = None
        self.pub_status: str | None = None  # последний опубликованный статус


class FleetMap:
    """Карта флота (потокобезопасна): позиции, якоря, границы зала, роли."""

    def __init__(self, track_limit: int = DEFAULT_TRACK_LIMIT,
                 stale_after: float = DEFAULT_STALE_AFTER,
                 now=time.monotonic):
        self._now = now
        self._lock = threading.Lock()
        self._vehicles: dict[str, _Vehicle] = {}
        self._anchors: list[dict] = []
        self._hall: dict | None = None
        self._track_limit = self._check_limit(track_limit)
        self._stale_after = _num(stale_after, "stale_after")
        self._changes: list[dict] = []

    # -- конфигурация

    def set_hall(self, hall: dict | None) -> None:
        """Границы зала в метрах; None — авто-масштаб по содержимому карты."""
        if hall is None:
            parsed = None
        else:
            if not isinstance(hall, dict):
                raise FleetMapError(
                    "hall: ожидается объект {x_min,x_max,y_min,y_max} либо null")
            unknown = set(hall) - set(_HALL_KEYS)
            if unknown:
                raise FleetMapError(f"hall: неизвестные поля {sorted(unknown)}")
            missing = set(_HALL_KEYS) - set(hall)
            if missing:
                raise FleetMapError(f"hall: не хватает полей {sorted(missing)}")
            parsed = {key: _num(hall[key], f"hall.{key}") for key in _HALL_KEYS}
            if not (parsed["x_min"] < parsed["x_max"]
                    and parsed["y_min"] < parsed["y_max"]):
                raise FleetMapError("hall: нужно x_min < x_max и y_min < y_max")
        with self._lock:
            self._hall = parsed

    def set_anchors(self, anchors: list) -> None:
        """Якоря UWB: [{"id": "A1", "x": .., "y": .., "z": ..}, ...]; пусто — снять."""
        if not isinstance(anchors, list):
            raise FleetMapError("anchors: ожидается список якорей")
        out = []
        seen = set()
        for i, item in enumerate(anchors):
            what = f"anchors[{i}]"
            if not isinstance(item, dict):
                raise FleetMapError(f"{what}: ожидается объект {{id,x,y,z}}")
            unknown = set(item) - set(_ANCHOR_KEYS)
            if unknown:
                raise FleetMapError(f"{what}: неизвестные поля {sorted(unknown)}")
            anchor_id = item.get("id")
            if not isinstance(anchor_id, str) or not anchor_id.strip():
                raise FleetMapError(f"{what}: id — непустая строка")
            if anchor_id in seen:
                raise FleetMapError(f"{what}: повторяющийся id {anchor_id!r}")
            seen.add(anchor_id)
            out.append({"id": anchor_id,
                        "x": _num(item.get("x"), f"{what}.x"),
                        "y": _num(item.get("y"), f"{what}.y"),
                        "z": _num(item.get("z", 0.0), f"{what}.z")})
        with self._lock:
            self._anchors = out

    def set_track_limit(self, value) -> None:
        """Ограничение длины трека (число точек на аппарат; старые отбрасываются)."""
        limit = self._check_limit(value)
        with self._lock:
            self._track_limit = limit
            for vehicle in self._vehicles.values():
                if len(vehicle.track) > limit:
                    del vehicle.track[:-limit]

    @staticmethod
    def _check_limit(value) -> int:
        if isinstance(value, float) and value.is_integer():
            value = int(value)  # JSON: 50.0 -> 50
        if isinstance(value, bool) or not isinstance(value, int):
            raise FleetMapError("track_limit: ожидается целое число")
        if not 1 <= value <= MAX_TRACK_LIMIT:
            raise FleetMapError(f"track_limit: вне диапазона 1..{MAX_TRACK_LIMIT}")
        return value

    # -- данные

    def report(self, name: str, x, y, z=0.0) -> None:
        """Позиция аппарата (LOCAL_POSITION_NED: x/y — плоскость зала, z — вниз)."""
        if not isinstance(name, str) or not name.strip():
            raise FleetMapError("имя аппарата — непустая строка")
        px = _num(x, f"{name}.x")
        py = _num(y, f"{name}.y")
        pz = _num(z, f"{name}.z")
        t = self._now()
        with self._lock:
            vehicle = self._vehicles.get(name)
            if vehicle is None:
                vehicle = self._vehicles[name] = _Vehicle(name)
            vehicle.track.append((px, py, pz, t))
            if len(vehicle.track) > self._track_limit:
                del vehicle.track[:-self._track_limit]
            self._note_status(vehicle, "alive")  # свежие данные — «жив»

    def set_role(self, name: str, role: str | None) -> None:
        """Назначить роль аппарату («земля» назначает: ACTIVE = №N).

        None / "" — снять роль («нет данных»). При назначении ACTIVE прежний
        ACTIVE автоматически уходит в STANDBY (software-plan §3.6). Аппарат
        без позиций заводится картой (явное действие оператора, статус
        «нет данных»).
        """
        if not isinstance(name, str) or not name.strip():
            raise FleetMapError("имя аппарата — непустая строка")
        if role is None or role == "":
            new_role = None
        elif isinstance(role, str) and role.upper() in ROLES:
            new_role = role.upper()
        else:
            raise FleetMapError(f"role: ожидается {' / '.join(ROLES)} либо null")
        with self._lock:
            vehicle = self._vehicles.get(name)
            if vehicle is None:
                vehicle = self._vehicles[name] = _Vehicle(name)
            if new_role == "ACTIVE":
                for other in self._vehicles.values():
                    if other is not vehicle and other.role == "ACTIVE":
                        self._note_role(other, "STANDBY")  # передача роли
            self._note_role(vehicle, new_role)

    def _note_role(self, vehicle: _Vehicle, role: str | None) -> None:
        """Сменить роль, зафиксировав изменение (для журнала событий)."""
        if vehicle.role == role:
            return
        self._changes.append({"kind": "role", "name": vehicle.name,
                              "from": vehicle.role, "to": role})
        vehicle.role = role

    def _note_status(self, vehicle: _Vehicle, status: str) -> None:
        """Опубликовать статус, зафиксировав переход (для журнала событий)."""
        if vehicle.pub_status == status:
            return
        self._changes.append({"kind": "link", "name": vehicle.name,
                              "from": vehicle.pub_status, "to": status})
        vehicle.pub_status = status

    def _status(self, vehicle: _Vehicle, now: float) -> tuple[str, float | None]:
        """Статус аппарата на момент now (та же логика, что в snapshot)."""
        if vehicle.track:
            age = max(now - vehicle.track[-1][3], 0.0)
            status = "alive" if age <= self._stale_after else "no_data"
        else:
            age = None
            status = "no_data"
        return status, age

    def drain_changes(self) -> list[dict]:
        """Накопленные изменения (роли/статусы) с прошлого вызова.

        Статусы оцениваются на текущий момент (как в snapshot): потеря/
        восстановление связи фиксируются даже без вызова snapshot. Изменения:
        {"kind": "role"|"link", "name", "from", "to"} — from None у статуса
        значит первый статус (появление аппарата). Порядок — хронологический.
        """
        with self._lock:
            now = self._now()
            for name in sorted(self._vehicles):
                vehicle = self._vehicles[name]
                status, _age = self._status(vehicle, now)
                self._note_status(vehicle, status)
            out = self._changes
            self._changes = []
        return out

    def role_map(self) -> dict[str, str | None]:
        """Имя аппарата -> роль (для связки с реестром SysID)."""
        with self._lock:
            return {name: vehicle.role
                    for name, vehicle in self._vehicles.items()}

    # -- снимок

    def snapshot(self) -> dict:
        """Состояние карты для API/клиента (JSON: координаты в метрах)."""
        with self._lock:
            now = self._now()
            vehicles = []
            for name in sorted(self._vehicles):
                vehicle = self._vehicles[name]
                status, age = self._status(vehicle, now)
                if vehicle.track:
                    x, y, z, _t = vehicle.track[-1]
                    last = {"x": _round(x), "y": _round(y), "z": _round(z)}
                else:
                    last = {"x": None, "y": None, "z": None}
                self._note_status(vehicle, status)
                track = [{"x": _round(px), "y": _round(py), "z": _round(pz)}
                         for px, py, pz, _t in vehicle.track]
                vehicles.append({
                    "name": vehicle.name, "status": status, "role": vehicle.role,
                    "age": round(age, 2) if age is not None else None,
                    **last, "track": track,
                })
            return {
                "hall": dict(self._hall) if self._hall else None,
                "anchors": [dict(a) for a in self._anchors],
                "track_limit": self._track_limit,
                "stale_after": self._stale_after,
                "vehicles": vehicles,
            }
