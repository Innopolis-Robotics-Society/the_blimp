"""hillog — формат лога стенда/сима для HIL-сверки («hillog v1»).

CSV с маркером версии: первая строка — `# hillog v1`, вторая — имена колонок
(первая обязательная — `t_us`), далее строки отсчётов. Пустая ячейка — нет
данных на этот момент (сигнал в логе есть, но не на каждом отсчёте).
`t_us` — время от начала сессии, мс, целое, строго возрастающее.

Словарь колонок (единицы — в именах), см. docs/hil-stand-logging.md:

| колонка | сигнал | источник на стенде (телеметрия) |
|---|---|---|
| t_us | время отсчёта, мкс | время приёма |
| pos_x_m, pos_y_m, pos_z_m | позиция, м (зал: x/y горизонталь, z вверх) | LOCAL_POSITION_NED (z инвертируется) |
| vel_x_mps, vel_y_mps, vel_z_mps | скорость, м/с (те же оси) | LOCAL_POSITION_NED |
| roll_rad, pitch_rad, yaw_rad | углы Эйлера ZYX, рад | ATTITUDE |
| thr_m0..thr_m3 | тяга моторов, DShot 0..2047 | SERVO_OUTPUT_RAW (servo1..4) |
| rc_roll, rc_pitch, rc_forward, rc_yaw | ручки, norm [-1..1] (ch1..ch4) | RC_CHANNELS |
| rc_arm_us | переключатель арминга, мкс (ch5, BLIMP_RC_ARM_CH) | RC_CHANNELS |
| armed | 0/1 — арминг | HEARTBEAT (MAV_MODE_FLAG_SAFETY_ARMED) |

Неизвестные колонки при чтении допускаются (сохраняются как есть) — формат
можно расширять обратно совместимо. Запись/чтение выполняются только здесь —
одна реализация формата (см. also docs/protocol.md).
"""

from __future__ import annotations

from pathlib import Path
from typing import Iterable, Mapping, Sequence

# Первая строка любого лога: маркер формата и версии.
MARKER = "# hillog v1"
FORMAT_VERSION = 1

# Каналы пульта (конвенция sim/sitl/manual_loop.hpp: ch1=roll, ch2=pitch,
# ch3=forward, ch4=yaw; арминг — BLIMP_RC_ARM_CH = ch5).
RC_COLUMNS = ("rc_roll", "rc_pitch", "rc_forward", "rc_yaw")
RC_ARM_COLUMN = "rc_arm_us"

# Канонический словарь колонок (порядок записи по умолчанию).
KNOWN_COLUMNS = (
    "t_us",
    "pos_x_m", "pos_y_m", "pos_z_m",
    "vel_x_mps", "vel_y_mps", "vel_z_mps",
    "roll_rad", "pitch_rad", "yaw_rad",
    "thr_m0", "thr_m1", "thr_m2", "thr_m3",
    "rc_roll", "rc_pitch", "rc_forward", "rc_yaw",
    "rc_arm_us",
    "armed",
)

# Число значений после запятой при записи (диффируемый, но точный CSV).
_WRITE_PREC = ".9g"


class HilLogError(ValueError):
    """Ошибка формата лога (маркер, колонки, значения)."""


def _format_value(value: float | int | None) -> str:
    """Ячейка CSV: пусто — нет данных; t_us — целое; прочее — .9g."""
    if value is None:
        return ""
    if isinstance(value, int):
        return str(value)
    return format(value, _WRITE_PREC)


def _normalize_row(columns: Sequence[str],
                   row: Mapping[str, float | int | None],
                   prev_t_us: int, where: str) -> dict[str, float | int | None]:
    """Отсчёт -> полный словарь по колонкам + проверка монотонности t_us."""
    t_us = row.get("t_us")
    if not isinstance(t_us, int) or t_us < 0:
        raise HilLogError(f"{where}: t_us должен быть целым >= 0, "
                          f"получено {t_us!r}")
    if t_us <= prev_t_us:
        raise HilLogError(
            f"{where}: t_us={t_us} не растёт (предыдущий {prev_t_us})")
    return {c: row.get(c) for c in columns}


class HilLog:
    """Лог hillog v1: колонки + отсчёты (строки CSV).

    Каждый отсчёт — словарь {колонка: значение}; t_us — int, остальное —
    float либо None (нет данных). Все отсчёты содержат все колонки.
    """

    def __init__(self, columns: Sequence[str],
                 rows: Iterable[Mapping[str, float | int | None]]):
        self.columns = tuple(columns)
        if not self.columns:
            raise HilLogError("нет колонок")
        if self.columns[0] != "t_us":
            raise HilLogError("первая колонка должна быть t_us")
        if len(set(self.columns)) != len(self.columns):
            raise HilLogError("повторяющиеся имена колонок")
        self.rows: list[dict[str, float | int | None]] = []
        for i, row in enumerate(rows):
            self.rows.append(_normalize_row(
                self.columns, row, self.rows[-1]["t_us"] if self.rows else -1,
                f"отсчёт {i}"))

    def __len__(self) -> int:
        return len(self.rows)

    def t_us(self) -> list[int]:
        """Метки времени всех отсчётов, мкс (строго возрастающие)."""
        return [int(r["t_us"]) for r in self.rows]

    def values(self, column: str) -> list[float | int | None]:
        """Значения колонки по отсчётам (None — нет данных)."""
        if column not in self.columns:
            raise HilLogError(f"нет колонки {column!r}")
        return [r[column] for r in self.rows]

    def span_s(self) -> float:
        """Длительность лога, с (0 для лога менее чем из двух отсчётов)."""
        t = self.t_us()
        return (t[-1] - t[0]) / 1e6 if len(t) >= 2 else 0.0

    def columns_with_data(self) -> tuple[str, ...]:
        """Колонки, в которых есть хотя бы один отсчёт с данными."""
        return tuple(c for c in self.columns
                     if any(r[c] is not None for r in self.rows))


def parse(text: str) -> HilLog:
    """Разбирает текст лога hillog v1; ошибки формата — HilLogError."""
    lines = text.splitlines()
    # Маркер формата — первая непустая строка.
    idx = 0
    while idx < len(lines) and not lines[idx].strip():
        idx += 1
    if idx >= len(lines):
        raise HilLogError("пустой лог: нет маркера формата")
    marker = lines[idx].strip()
    if marker != MARKER:
        if marker.startswith("# hillog v"):
            raise HilLogError(f"неподдерживаемая версия формата: {marker!r}, "
                              f"ожидается {MARKER!r}")
        raise HilLogError(f"нет маркера формата {MARKER!r} в первой строке "
                          f"(получено {marker!r})")
    idx += 1

    # Шапка: первая строка без комментариев/пустая.
    header = None
    while idx < len(lines):
        line = lines[idx].strip()
        if line and not line.startswith("#"):
            header = [c.strip() for c in line.split(",")]
            break
        idx += 1
    if header is None:
        raise HilLogError("нет шапки с именами колонок")
    log = HilLog(header, [])  # валидация колонок (t_us первый, без повторов)
    idx += 1

    # Отсчёты: значения через запятую, пустая ячейка — нет данных.
    for line_no in range(idx, len(lines)):
        line = lines[line_no].strip()
        if not line or line.startswith("#"):
            continue
        cells = [c.strip() for c in line.split(",")]
        if len(cells) != len(header):
            raise HilLogError(
                f"строка {line_no + 1}: ожидалось {len(header)} значений, "
                f"получено {len(cells)}")
        row: dict[str, float | int | None] = {}
        for name, cell in zip(header, cells):
            if not cell:
                row[name] = None
                continue
            try:
                row[name] = int(cell) if name == "t_us" else float(cell)
            except ValueError:
                raise HilLogError(
                    f"строка {line_no + 1}: {name}={cell!r} — не число") from None
        try:
            log.rows.append(_normalize_row(
                header, row, log.rows[-1]["t_us"] if log.rows else -1,
                f"строка {line_no + 1}"))
        except HilLogError as e:
            raise HilLogError(str(e)) from None
    return log


def dumps(log: HilLog) -> str:
    """Текст лога hillog v1 (маркер, шапка, отсчёты)."""
    out = [MARKER, ",".join(log.columns)]
    for row in log.rows:
        out.append(",".join(_format_value(row[c]) for c in log.columns))
    return "\n".join(out) + "\n"


def load(path: str | Path) -> HilLog:
    """Читает лог из файла."""
    return parse(Path(path).read_text(encoding="utf-8"))


def save(path: str | Path, log: HilLog) -> None:
    """Пишет лог в файл."""
    Path(path).write_text(dumps(log), encoding="utf-8")
