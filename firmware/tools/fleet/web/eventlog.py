"""Журнал событий флота: накопление с лимитом длины, порядок, таймстампы.

События флота (D4, issue #29): смена ролей, потеря/восстановление связи,
команды оператора, полученные статусы; миссии (D3, issue #28): заливка,
старт, отмена, выполнение. Категории — `EVENT_KINDS`.

Детерминированность: порядок — монотонный счётчик seq (хронологический);
время берётся из инжектируемых часов (`now`, по умолчанию wall-clock —
только для отображения оператору), в тестах — FakeClock, без wall-clock
в логике. Старые события отбрасываются по лимиту длины (счётчик dropped) —
журнал не растёт бесконечно. Читается инкрементально (`snapshot(after)`),
как лог работ: `?after=seq` отдаёт только новые события. Курсор чужого
запуска сервера (after больше текущего seq — seq растёт только вверх)
распознаётся как устаревший: журнал отдаётся с начала с флагом `reset` —
клиент ресинхронизируется ОДНИМ ответом, без перечитываний/петель.
"""

from __future__ import annotations

import threading
import time

#: категории событий журнала
EVENT_KINDS = ("role", "link", "command", "status", "mission")

DEFAULT_LIMIT = 200
MAX_LIMIT = 10_000


class EventLogError(ValueError):
    """Ошибка данных журнала событий (400 в HTTP API)."""


def _check_limit(value) -> int:
    if isinstance(value, float) and value.is_integer():
        value = int(value)  # JSON: 200.0 -> 200
    if isinstance(value, bool) or not isinstance(value, int):
        raise EventLogError("limit: ожидается целое число")
    if not 1 <= value <= MAX_LIMIT:
        raise EventLogError(f"limit: вне диапазона 1..{MAX_LIMIT}")
    return value


class EventLog:
    """Журнал событий (потокобезопасен): лимит длины, порядок seq, таймстампы."""

    def __init__(self, limit: int = DEFAULT_LIMIT, now=time.time):
        self._now = now
        self._limit = _check_limit(limit)
        self._lock = threading.Lock()
        self._events: list[dict] = []
        self._seq = 0
        self._dropped = 0

    def add(self, kind: str, message: str, target: str | None = None) -> dict:
        """Добавить событие и вернуть его (старые отбрасываются по лимиту)."""
        if kind not in EVENT_KINDS:
            raise EventLogError(f"kind: ожидается {' / '.join(EVENT_KINDS)}")
        if not isinstance(message, str) or not message.strip():
            raise EventLogError("message: непустая строка")
        if target is not None and (not isinstance(target, str)
                                   or not target.strip()):
            raise EventLogError("target: непустая строка либо null")
        with self._lock:
            self._seq += 1
            event = {"seq": self._seq, "t": round(self._now(), 3),
                     "kind": kind, "target": target, "message": message}
            self._events.append(event)
            self._trim()
            return dict(event)

    def set_limit(self, value) -> None:
        """Изменить лимит длины (старые события отбрасываются сразу)."""
        limit = _check_limit(value)
        with self._lock:
            self._limit = limit
            self._trim()

    def snapshot(self, after: int = 0) -> dict:
        """События с seq > after (инкрементальное чтение) + итоги журнала.

        after больше текущего seq возможно только у курсора чужого запуска
        сервера (после рестарта seq начинается с нуля): такой курсор
        считается устаревшим, события отдаются с начала, в ответе
        reset=True — клиент сбрасывает свой курсор/вид и берёт `after` из
        ответа (одна ротация, без повторных запросов).
        """
        if isinstance(after, bool) or not isinstance(after, int) or after < 0:
            raise EventLogError("after: целое число >= 0")
        with self._lock:
            reset = after > self._seq  # seq монотонно растёт — иначе не бывает
            events = [dict(e) for e in self._events
                      if e["seq"] > (0 if reset else after)]
            return {"events": events, "after": self._seq, "reset": reset,
                    "dropped": self._dropped, "limit": self._limit}

    def _trim(self) -> None:
        while len(self._events) > self._limit:
            self._events.pop(0)
            self._dropped += 1
