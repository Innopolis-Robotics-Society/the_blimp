"""hil — инструмент HIL-сверки: логи стенда, replay, сравнение sim vs real.

Митигация риска «сим не похож на железо» (backlog/software-plan.md §1,
roadmap, трек F, issue #37): лог стендовой сессии снимается в формате
`hillog v1` (CSV, см. docs/hil-stand-logging.md), проигрывается через то же
ядро/сим (replay_host/ + sim/sitl/manual_loop) и сравнивается с логом
симулятора (метрики расхождений: RMS/макс., лаг по взаимной корреляции).

Запуск: python3 tools/hil <подкоманда> — record / validate / replay / compare.
"""

from .compare import (
    CompareError,
    ComparisonReport,
    SignalStats,
    compare_logs,
    format_report,
)
from .hillog import (
    FORMAT_VERSION,
    KNOWN_COLUMNS,
    MARKER,
    RC_ARM_COLUMN,
    RC_COLUMNS,
    HilLog,
    HilLogError,
    dumps,
    load,
    parse,
    save,
)
from .record import StandRecorder, collect, us_to_norm
from .replay import (
    DEFAULT_RC,
    ENGINE_NAME,
    EngineNotFoundError,
    ReplayError,
    build_engine,
    replay_log,
    run_engine,
)

__version__ = "0.1.0"

__all__ = [
    "CompareError", "ComparisonReport", "DEFAULT_RC", "ENGINE_NAME",
    "EngineNotFoundError", "FORMAT_VERSION", "HilLog", "HilLogError",
    "KNOWN_COLUMNS", "MARKER", "RC_ARM_COLUMN", "RC_COLUMNS", "ReplayError",
    "SignalStats", "StandRecorder", "build_engine", "collect",
    "compare_logs", "dumps", "format_report", "load", "parse",
    "replay_log", "run_engine", "save", "us_to_norm",
]
