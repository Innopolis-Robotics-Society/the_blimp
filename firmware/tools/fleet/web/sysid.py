"""Реестр SysID сети: агрегация идентификаторов MAVLink из всех источников.

Модель данных для вида «SysID одним экраном» (D4, issue #29):

* SysID 1..N — по одному на аппарат (`BLIMP_SYSID`, software-plan §3.6);
  один SysID может слышаться из нескольких источников (монитор узла,
  внешний feed моста/сима) — наблюдения агрегируются в одну запись;
* для каждого SysID: статус («жив» — есть свежие наблюдения / «нет данных» —
  наблюдений нет или они старше stale_after), источники, последние данные
  телеметрии (по сообщениям) и счётчики сообщений;
* имя аппарата — явная привязка (`bind`) к аппарату карты флота: роль
  ACTIVE/STANDBY НЕ дублируется здесь — она живёт в FleetMap (назначение —
  `/api/fleet/role`, software-plan §3.6) и подмешивается в снимок бэкендом;
* «полученные статусы»: появление нового SysID фиксируется как изменение
  (drain_changes) — бэкенд пишет его в журнал событий.

Допущение (см. handoff): источник наблюдения не определяет принадлежность
SysID аппарату — привязка всегда явная (bind / name в feed), данных не
выдумываем. Время — инжектируемые часы (по умолчанию monotonic; детерминизм
в тестах — FakeClock).
"""

from __future__ import annotations

import math
import threading
import time

DEFAULT_STALE_AFTER = 5.0
MAX_SYSID = 255  # SysID в MAVLink — один байт (0 невалиден — не источник)


class SysIdError(ValueError):
    """Ошибка данных реестра SysID (400 в HTTP API)."""


def _num(value, what: str) -> float:
    """Число -> float; bool/строки/NaN/inf -> SysIdError."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SysIdError(f"{what}: ожидается число")
    out = float(value)
    if not math.isfinite(out):
        raise SysIdError(f"{what}: не конечное число")
    return out


def _check_sysid(value) -> int:
    if isinstance(value, float) and value.is_integer():
        value = int(value)  # JSON: 42.0 -> 42
    if isinstance(value, bool) or not isinstance(value, int):
        raise SysIdError(f"sysid: ожидается целое число 1..{MAX_SYSID}")
    if not 1 <= value <= MAX_SYSID:
        raise SysIdError(f"sysid: вне диапазона 1..{MAX_SYSID}")
    return value


def _check_str(value, what: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise SysIdError(f"{what}: непустая строка")
    return value


def _check_str_or_none(value, what: str) -> str | None:
    """None / "" -> None (снять); иначе — непустая строка."""
    if value is None or value == "":
        return None
    return _check_str(value, what)


def _check_data(data) -> dict[str, dict]:
    """{имя сообщения: {поле: значение}} -> dict; мусор -> SysIdError."""
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise SysIdError("data: ожидается объект {сообщение: {поле: значение}}")
    out: dict[str, dict] = {}
    for msg, values in data.items():
        if not isinstance(msg, str) or not msg:
            raise SysIdError("data: имя сообщения — непустая строка")
        if not isinstance(values, dict):
            raise SysIdError(f"data.{msg}: ожидается объект значений")
        out[msg] = values
    return out


class _SysIdEntry:
    """Запись SysID: источники, привязка к аппарату, последние данные."""

    __slots__ = ("sysid", "name", "sources", "first_seen", "last_seen",
                 "last_data", "msgs", "announced")

    def __init__(self, sysid: int):
        self.sysid = sysid
        self.name: str | None = None
        self.sources: set[str] = set()
        self.first_seen: float | None = None
        self.last_seen: float | None = None
        self.last_data: dict[str, dict] = {}   # сообщение -> последние значения
        self.msgs: dict[str, int] = {}         # сообщение -> сколько раз видели
        self.announced = False                 # появление уже в изменениях


class SysIdRegistry:
    """Реестр SysID (потокобезопасен): наблюдения, привязки, снимок, изменения."""

    def __init__(self, stale_after: float = DEFAULT_STALE_AFTER, now=time.monotonic):
        self._now = now
        self._stale_after = _num(stale_after, "stale_after")
        self._lock = threading.Lock()
        self._entries: dict[int, _SysIdEntry] = {}
        self._changes: list[dict] = []

    # -- данные

    def sight(self, sysid, source, name=None, data=None) -> None:
        """Один факт наблюдения SysID из источника (монитор/внешний feed).

        name — необязательная привязка к аппарату карты: действует только
        если привязки ещё нет (первая не выдумывается заново); явное
        переопределение — через bind. data — последние значения телеметрии
        ({сообщение: {поле: значение}}).
        """
        sid = _check_sysid(sysid)
        src = _check_str(source, "source")
        nm = _check_str_or_none(name, "name")
        payload = _check_data(data)
        with self._lock:
            entry = self._entries.get(sid)
            if entry is None:
                entry = self._entries[sid] = _SysIdEntry(sid)
            if not entry.announced:
                entry.announced = True
                self._changes.append({"kind": "status", "sysid": sid,
                                      "from": None, "to": "alive",
                                      "source": src})
            now = self._now()
            if entry.first_seen is None:
                entry.first_seen = now
            entry.last_seen = now
            entry.sources.add(src)
            if entry.name is None and nm is not None:
                entry.name = nm
            for msg, values in payload.items():
                entry.last_data[msg] = dict(values)
                entry.msgs[msg] = entry.msgs.get(msg, 0) + 1

    def bind(self, sysid, name) -> None:
        """Привязать SysID к аппарату карты (его имя живёт в FleetMap).

        None / "" — снять привязку. Неизвестный SysID заводится реестром
        (явное действие оператора, статус «нет данных» до первых данных) —
        как set_role в карте флота.
        """
        sid = _check_sysid(sysid)
        nm = _check_str_or_none(name, "name")
        with self._lock:
            entry = self._entries.get(sid)
            if entry is None:
                entry = self._entries[sid] = _SysIdEntry(sid)
            entry.name = nm

    # -- изменения (для журнала событий)

    def drain_changes(self) -> list[dict]:
        """Накопленные события реестра (появление SysID) с прошлого вызова.

        События: {"kind": "status", "sysid", "from": None, "to": "alive",
        "source"} — «получен статус» нового SysID. Порядок — хронологический.
        """
        with self._lock:
            out = self._changes
            self._changes = []
        return out

    # -- снимок

    def snapshot(self) -> dict:
        """Снимок реестра для API/клиента: SysID по возрастанию."""
        with self._lock:
            now = self._now()
            sysids = []
            for sid in sorted(self._entries):
                entry = self._entries[sid]
                if entry.last_seen is None:
                    age, status = None, "no_data"
                else:
                    age = max(now - entry.last_seen, 0.0)
                    status = "alive" if age <= self._stale_after else "no_data"
                sysids.append({
                    "sysid": sid, "name": entry.name, "status": status,
                    "age": round(age, 2) if age is not None else None,
                    "sources": sorted(entry.sources),
                    "msgs": dict(sorted(entry.msgs.items())),
                    "last_data": {msg: dict(vals)
                                  for msg, vals in sorted(entry.last_data.items())},
                })
        return {"stale_after": self._stale_after, "sysids": sysids}
