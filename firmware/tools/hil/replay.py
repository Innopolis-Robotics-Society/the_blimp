"""replay — проигрывание лога стенда через то же ядро/сим, что и blimp_sim.

Движок — хостовая программа `hil_replay` (replay_host/hil_replay.cpp):
она собирается из тех же исходников, что и цикл SITL
(`sim/sitl/manual_loop.cpp` + `sim/physics/physics.cpp` + модули `src/core/`),
поэтому replay исполняет настоящий код ядра: RC-программа лога ->
control -> mixer -> моторы -> физика -> сопоставимые сигналы.

Сборка выполняется лениво (кэшируется, пересборка при изменении исходников),
компилятор — $CXX либо c++/g++/clang++. Сторонних зависимостей нет.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

from .hillog import KNOWN_COLUMNS, HilLog

# Каталог firmware/ (…/firmware/tools/hil/replay.py -> parents[2]).
FIRMWARE_DIR = Path(__file__).resolve().parents[2]

# Исходники движка: ядро прошивки + физика/контур сима (как у blimp_sim).
ENGINE_SOURCES = (
    "src/core/control/control.cpp",
    "src/core/estimator/estimator.cpp",
    "src/core/failsafe/failsafe.cpp",
    "src/core/mixer/mixer.cpp",
    "src/core/motors/motor_output.cpp",
    "src/core/rc/crsf.cpp",
    "sim/physics/physics.cpp",
    "sim/sitl/manual_loop.cpp",
)
ENGINE_HOST_SRC = Path(__file__).resolve().parent / "replay_host" / "hil_replay.cpp"
ENGINE_NAME = "hil_replay"

# Дефолты недостающих каналов RC — как у blimp_sim (см. sim/sitl/main.cpp).
DEFAULT_RC = {
    "rc_roll": 0.0,
    "rc_pitch": 0.0,
    "rc_forward": -1.0,  # газ вниз — тяги нет
    "rc_yaw": 0.0,
    "rc_arm_us": 1000.0,  # разарминг
}

# Поля строки вывода движка (см. replay_host/hil_replay.cpp).
_ENGINE_FIELDS = (
    "t_us",
    "pos_x_m", "pos_y_m", "pos_z_m",
    "vel_x_mps", "vel_y_mps", "vel_z_mps",
    "roll_rad", "pitch_rad", "yaw_rad",
    "thr_m0", "thr_m1", "thr_m2", "thr_m3",
    "armed",
)


class ReplayError(RuntimeError):
    """Ошибка replay (сборка движка, формат обмена с движком)."""


class EngineNotFoundError(ReplayError):
    """Не найден компилятор C++ для сборки движка replay."""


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
    """Каталог кэша движка: $BLIMP_HIL_CACHE либо ~/.cache/the_blimp/hil."""
    env = os.environ.get("BLIMP_HIL_CACHE")
    if env:
        return Path(env)
    return Path.home() / ".cache" / "the_blimp" / "hil"


def build_engine(cache_dir: str | Path | None = None,
                 compiler: str | None = None, force: bool = False) -> Path:
    """Собирает (или берёт из кэша) движок `hil_replay`; путь к нему.

    Пересборка — если бинарник отсутствует либо старее любого исходника.
    Нет компилятора — EngineNotFoundError; ошибка сборки — ReplayError.
    """
    out_dir = Path(cache_dir) if cache_dir is not None else _cache_dir()
    out = out_dir / ENGINE_NAME
    sources = [ENGINE_HOST_SRC] + [FIRMWARE_DIR / s for s in ENGINE_SOURCES]
    newest = max(s.stat().st_mtime for s in sources)
    if not force and out.exists() and out.stat().st_mtime >= newest:
        return out

    cxx = compiler if compiler is not None else find_compiler()
    if cxx is None:
        raise EngineNotFoundError(
            "не найден компилятор C++ (нужен c++/g++/clang++ либо $CXX) — "
            "replay недоступен")

    out_dir.mkdir(parents=True, exist_ok=True)
    cmd = [cxx, "-std=c++20", "-O2", "-Wall",
           "-I", str(FIRMWARE_DIR / "src"),
           "-I", str(FIRMWARE_DIR),
           *map(str, sources), "-o", str(out)]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True)
    except FileNotFoundError:
        raise EngineNotFoundError(
            f"не удалось запустить компилятор {cxx!r}") from None
    if proc.returncode != 0:
        raise ReplayError(
            f"сборка движка replay не удалась ({cxx}):\n{proc.stderr}")
    return out


def run_engine(engine: str | Path,
               samples: list[tuple[int, float, float, float, float, float]],
               max_dt_s: float = 0.01) -> list[dict[str, float | int]]:
    """Прогоняет RC-программу через движок; строки сигналов на моменты t_us.

    samples — [(t_us, rc_roll, rc_pitch, rc_forward, rc_yaw, rc_arm_us)].
    """
    if not samples:
        raise ReplayError("пустая RC-программа: нечего проигрывать")
    if max_dt_s <= 0:
        raise ReplayError("--max-dt должен быть > 0")
    stdin_text = "".join(
        f"{int(t_us)} {roll:.9g} {pitch:.9g} {fwd:.9g} {yaw:.9g} {arm:.9g}\n"
        for t_us, roll, pitch, fwd, yaw, arm in samples)
    try:
        proc = subprocess.run([str(engine), "--max-dt", format(max_dt_s, ".9g")],
                              input=stdin_text, capture_output=True, text=True)
    except FileNotFoundError:
        raise ReplayError(
            f"движок replay не найден: {engine} (соберите: hil replay без "
            f"--engine)") from None
    if proc.returncode != 0:
        raise ReplayError(
            f"движок replay завершился с кодом {proc.returncode}:\n"
            f"{proc.stderr}")
    rows: list[dict[str, float | int]] = []
    for i, line in enumerate(proc.stdout.splitlines()):
        if not line.strip():
            continue
        cells = line.split()
        if len(cells) != len(_ENGINE_FIELDS):
            raise ReplayError(
                f"движок replay: строка {i + 1}: ожидалось "
                f"{len(_ENGINE_FIELDS)} значений, получено {len(cells)}")
        row: dict[str, float | int] = {"t_us": int(cells[0])}
        for name, cell in zip(_ENGINE_FIELDS[1:], cells[1:]):
            row[name] = int(cell) if name == "armed" else float(cell)
        rows.append(row)
    if len(rows) != len(samples):
        raise ReplayError(
            f"движок replay: {len(rows)} строк вывода на {len(samples)} входа")
    return rows


def replay_log(log: HilLog, max_dt_s: float = 0.01,
           engine: str | Path | None = None) -> HilLog:
    """Проигрывает лог через то же ядро/сим; HilLog сопоставимых сигналов.

    RC-каналы берутся из лога (пустые ячейки и отсутствующие колонки —
    дефолты DEFAULT_RC); выходной лог содержит полный словарь KNOWN_COLUMNS:
    сигналы ядра/сима + эхо RC из входного лога.
    """
    if engine is None:
        engine = build_engine()
    rc_names = ("rc_roll", "rc_pitch", "rc_forward", "rc_yaw", "rc_arm_us")
    samples = []
    for row in log.rows:
        samples.append((
            int(row["t_us"]),
            *(float(row[n]) if row.get(n) is not None else DEFAULT_RC[n]
              for n in rc_names)))
    out_rows = run_engine(engine, samples, max_dt_s=max_dt_s)
    rows = []
    for src, sig in zip(log.rows, out_rows):
        row = dict(sig)
        for name in rc_names:
            v = src.get(name)
            row[name] = float(v) if v is not None else DEFAULT_RC[name]
        rows.append(row)
    return HilLog(KNOWN_COLUMNS, rows)
