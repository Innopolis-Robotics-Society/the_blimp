"""record — запись лога стенда из MAVLink-телеметрии (формат hillog v1).

Источник — телеметрия борта (docs/protocol.md): LOCAL_POSITION_NED
(позиция/скорость), ATTITUDE (углы), SERVO_OUTPUT_RAW (тяга DShot),
RC_CHANNELS (ручки и переключатель арминга), HEARTBEAT (арминг). Значения
попадают в колонки hillog (см. hillog.py и docs/hil-stand-logging.md);
колонки, по которым не было ни одного сообщения, остаются пустыми.

Отсчёты пишутся с фиксированной частотой (последнее известное значение —
запоминание нулевого порядка). Приём сообщений — collect() поверх соединения
pymavlink (duck-typed: recv_match со _timestamp у сообщений).
"""

from __future__ import annotations

import time
from typing import Any, Mapping

from .hillog import HilLog, KNOWN_COLUMNS

# HEARTBEAT.base_mode: бит арминга (MAV_MODE_FLAG_SAFETY_ARMED).
MAV_MODE_FLAG_SAFETY_ARMED = 128

# Масштаб ручек CRSF (core/rc/crsf.hpp): norm = (us - 1500) / 512.
_RC_US_CENTER = 1500.0
_RC_US_PER_NORM = 512.0

# Нормализованная ручка по ширине импульса, мкс (каналы ch1..ch4).
def us_to_norm(us: int | float) -> float:
    return (float(us) - _RC_US_CENTER) / _RC_US_PER_NORM


class StandRecorder:
    """Накапливает телеметрию и строит лог стенда (hillog v1).

    Пример:
        rec = StandRecorder(rate_hz=20.0)
        rec.feed("ATTITUDE", {"roll": 0.1, "pitch": 0.0, "yaw": 1.5}, 1000)
        log = rec.finish()
    """

    def __init__(self, rate_hz: float = 20.0):
        if rate_hz <= 0:
            raise ValueError("rate_hz должен быть > 0")
        self.period_us = int(round(1e6 / rate_hz))
        self._latest: dict[str, float] = {}
        self._rows: list[dict[str, float | int | None]] = []
        self._next_t_us: int | None = None
        self._last_t_us: int | None = None

    def feed(self, msg_type: str, values: Mapping[str, Any], t_us: int) -> None:
        """Одно принятое сообщение телеметрии (время приёма — t_us, мкс).

        Отсчёт с меткой T содержит последнее известное значение каждого
        сигнала из сообщений с меткой <= T (запоминание нулевого порядка).
        """
        if self._next_t_us is None:
            self._next_t_us = t_us
        # Отсчёты с меткой < t_us закрыты — дописываем их ДО обновления,
        # чтобы в отсчёт T попадали только сообщения с меткой <= T.
        while t_us > self._next_t_us:
            self._emit(self._next_t_us)
            self._next_t_us += self.period_us
        self._update(msg_type, values)
        self._last_t_us = t_us

    def _update(self, msg_type: str, values: Mapping[str, Any]) -> None:
        if msg_type == "LOCAL_POSITION_NED":
            # NED (z вниз) -> координаты зала (z вверх), см. hillog.py.
            self._put("pos_x_m", values.get("x"))
            self._put("pos_y_m", values.get("y"))
            self._put("pos_z_m", _neg(values.get("z")))
            self._put("vel_x_mps", values.get("vx"))
            self._put("vel_y_mps", values.get("vy"))
            self._put("vel_z_mps", _neg(values.get("vz")))
        elif msg_type == "ATTITUDE":
            self._put("roll_rad", values.get("roll"))
            self._put("pitch_rad", values.get("pitch"))
            self._put("yaw_rad", values.get("yaw"))
        elif msg_type == "SERVO_OUTPUT_RAW":
            for i in range(4):
                self._put(f"thr_m{i}", values.get(f"servo{i + 1}_raw"))
        elif msg_type in ("RC_CHANNELS", "RC_CHANNELS_OVERRIDE"):
            for i, name in enumerate(
                    ("rc_roll", "rc_pitch", "rc_forward", "rc_yaw")):
                us = values.get(f"chan{i + 1}_raw")
                if us is not None:
                    self._put(name, us_to_norm(us))
            if values.get("chan5_raw") is not None:
                self._put("rc_arm_us", float(values["chan5_raw"]))
        elif msg_type == "HEARTBEAT":
            base_mode = values.get("base_mode")
            if base_mode is not None:
                armed = bool(int(base_mode) & MAV_MODE_FLAG_SAFETY_ARMED)
                self._put("armed", 1.0 if armed else 0.0)

    def _put(self, name: str, value: Any) -> None:
        if value is not None:
            self._latest[name] = float(value)

    def _emit(self, t_us: int) -> None:
        row: dict[str, float | int | None] = {
            name: self._latest.get(name) for name in KNOWN_COLUMNS}
        row["t_us"] = t_us
        self._rows.append(row)

    def finish(self) -> HilLog:
        """Завершает лог: последний отсчёт — на момент последнего сообщения."""
        if self._last_t_us is not None and (
                not self._rows or self._rows[-1]["t_us"] < self._last_t_us):
            self._emit(self._last_t_us)
        return HilLog(KNOWN_COLUMNS, self._rows)


def _neg(value: Any) -> float | None:
    return None if value is None else -float(value)


def collect(conn: Any, recorder: StandRecorder, duration_s: float,
            max_messages: int | None = None) -> int:
    """Собирает телеметрию из соединения pymavlink в рекордер.

    conn — mavutil-соединение (duck-typed: recv_match(blocking, timeout));
    время отсчётов — msg._timestamp (pymavlink ставит время приёма),
    отсчёт от первого сообщения. Возвращает число принятых сообщений.
    """
    deadline = time.monotonic() + duration_s
    t0: float | None = None
    count = 0
    while time.monotonic() < deadline:
        if max_messages is not None and count >= max_messages:
            break
        msg = conn.recv_match(blocking=True, timeout=0.2)
        if msg is None:
            continue
        ts = getattr(msg, "_timestamp", None)
        if ts is None:
            ts = time.time()
        if t0 is None:
            t0 = ts
        recorder.feed(msg.get_type(), msg.to_dict(), int((ts - t0) * 1e6))
        count += 1
    return count
