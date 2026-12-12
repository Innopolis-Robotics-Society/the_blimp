"""CLI инструмента HIL-сверки: запись, проверка, replay и сравнение логов.

Подкоманды:
  record    запись лога стенда из MAVLink-телеметрии (hillog v1)
  validate  проверка формата лога + краткая сводка
  replay    проиграть лог через то же ядро/сим (manual_loop + physics)
  compare   сравнить логи sim vs real: метрики расхождений + отчёт

Запуск: python3 tools/hil <подкоманда> [--help]
Спецификация формата и процедура стенда: docs/hil-stand-logging.md.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from . import compare as compare_mod
from . import record as record_mod
from . import replay as replay_mod
from .hillog import HilLogError, load, save


def _fail(msg: str) -> int:
    print(f"ошибка: {msg}", file=sys.stderr)
    return 1


def cmd_record(args: argparse.Namespace) -> int:
    """Запись лога стенда из телеметрии (pymavlink)."""
    try:
        from pymavlink import mavutil
    except ImportError:
        return _fail("нужен pymavlink (pip install -r firmware/requirements.txt)")
    rec = record_mod.StandRecorder(rate_hz=args.rate)
    try:
        conn = mavutil.mavlink_connection(args.url)
    except Exception as e:  # noqa: BLE001 — pymavlink кидает разное
        return _fail(f"не удалось открыть соединение {args.url!r}: {e}")
    print(f"запись лога: {args.url} -> {args.output} "
          f"({args.seconds:g} с, {args.rate:g} Гц); Ctrl-C — остановить")
    try:
        count = record_mod.collect(conn, rec, args.seconds)
    except KeyboardInterrupt:
        count = -1
    log = rec.finish()
    save(args.output, log)
    span = log.span_s()
    print(f"принято сообщений: {max(count, 0)}; отсчётов: {len(log)}; "
          f"длительность: {span:.2f} с")
    print(f"сигналы с данными: {', '.join(log.columns_with_data())}")
    return 0


def cmd_validate(args: argparse.Namespace) -> int:
    """Проверка формата лога + сводка."""
    try:
        log = load(args.log)
    except (OSError, HilLogError) as e:
        return _fail(f"{args.log}: {e}")
    print(f"{args.log}: hillog v1, {len(log)} отсчётов, "
          f"{log.span_s():.3f} с, колонок: {len(log.columns)}")
    print("сигналы с данными: " + ", ".join(log.columns_with_data()))
    return 0


def cmd_replay(args: argparse.Namespace) -> int:
    """Проигрывание лога через то же ядро/сим."""
    try:
        log = load(args.input)
    except (OSError, HilLogError) as e:
        return _fail(f"{args.input}: {e}")
    out_path = Path(args.output) if args.output else \
        Path(args.input).with_suffix(".replay.csv")
    try:
        out_log = replay_mod.replay_log(log, max_dt_s=args.max_dt,
                                    engine=args.engine)
    except replay_mod.EngineNotFoundError as e:
        return _fail(str(e))
    except replay_mod.ReplayError as e:
        return _fail(f"replay: {e}")
    save(out_path, out_log)
    print(f"replay: {len(log)} отсчётов -> {out_path} "
          f"({out_log.span_s():.3f} с, max_dt={args.max_dt:g} с)")
    return 0


def cmd_compare(args: argparse.Namespace) -> int:
    """Сравнение sim vs real: метрики расхождений + текстовый отчёт."""
    try:
        sim_log = load(args.sim)
        real_log = load(args.real)
    except (OSError, HilLogError) as e:
        return _fail(str(e))
    try:
        report = compare_mod.compare_logs(
            sim_log, real_log, t_shift_s=args.t_shift_s,
            lag_max_s=args.lag_max_s)
    except compare_mod.CompareError as e:
        return _fail(str(e))
    text = compare_mod.format_report(report)
    print(text, end="")
    if args.output:
        Path(args.output).write_text(text, encoding="utf-8")
        print(f"отчёт записан: {args.output}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="hil",
        description="HIL-сверка: логи стенда, replay, сравнение sim vs real")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("record",
                       help="записать лог стенда из MAVLink-телеметрии")
    p.add_argument("url",
                   help="источник pymavlink: udp:127.0.0.1:14550, /dev/ttyUSB0")
    p.add_argument("-o", "--output", required=True, help="файл лога (CSV)")
    p.add_argument("--seconds", type=float, default=30.0,
                   help="длительность записи, с (по умолчанию 30)")
    p.add_argument("--rate", type=float, default=20.0,
                   help="частота отсчётов лога, Гц (по умолчанию 20)")
    p.set_defaults(func=cmd_record)

    p = sub.add_parser("validate", help="проверить формат лога")
    p.add_argument("log", help="файл лога (CSV)")
    p.set_defaults(func=cmd_validate)

    p = sub.add_parser("replay",
                       help="проиграть лог через то же ядро/сим")
    p.add_argument("input", help="входной лог (RC-программа + сигналы)")
    p.add_argument("-o", "--output",
                   help="файл выходного лога (по умолчанию *.replay.csv)")
    p.add_argument("--max-dt", type=float, default=0.01,
                   help="максимальный шаг интегрирования, с (по умолчанию 0.01)")
    p.add_argument("--engine",
                   help="путь к собранному движку hil_replay (иначе сборка)")
    p.set_defaults(func=cmd_replay)

    p = sub.add_parser("compare", help="сравнить логи sim vs real")
    p.add_argument("sim", help="лог sim (симулятор)")
    p.add_argument("real", help="лог real (стенд)")
    p.add_argument("-o", "--output", help="файл отчёта (дополнительно к stdout)")
    p.add_argument("--t-shift-s", type=float, default=0.0,
                   help="сдвиг времени sim, с (тонкая подгонка выставления)")
    p.add_argument("--lag-max-s", type=float, default=2.0,
                   help="максимум оцениваемого лага, с (по умолчанию 2)")
    p.set_defaults(func=cmd_compare)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    return args.func(args)
