"""fleet — единый инструмент управления сетью ESP-точек (DroneBridge for ESP32).

Подкоманды:
  doctor     состояние usbipd/портов + рекомендации
  discover   опрос узлов: чип/MAC, настройки NVS, HTTP-инфо
  flash      полная прошивка узла (erase + write по адресам релиза;
             serial/USB, serial-over-IP или HTTP OTA — узел уже в сети)
  ota        OTA-обновление прошивки по сети без USB (настройки сохраняются)
  reboot     удалённая перезагрузка узла через его HTTP API (без USB)
  provision  применить настройки без веб-морды (NVS-образ / HTTP)
  monitor    снять трафик узла: MAVLink + CRSF статистика, LQ
  link-test  тест эфира между двумя узлами (кадры туда-сюда, задержки)
  cmd        сырой вывод в узел (hex или текст) для отладки
  web        веб-интерфейс управления сетью (дашборд/узел/монитор/линк/консоль)

Запуск: python3 tools/fleet <подкоманда> [--help]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import db_params
import doctor as doctor_mod
import discover as discover_mod
import linktest
import monitor as monitor_mod
import nodes as nodes_mod
import provision as provision_mod
import rawcmd
import remote
from esptool_client import Esptool, EsptoolError
from safeio import list_serial_ports, open_checked as _open_checked  # noqa: F401

DEFAULT_BAUD = 57600  # baud прошивки DroneBridge по умолчанию (и наш)


def _fail(msg: str) -> int:
    print(f"ошибка: {msg}", file=sys.stderr)
    return 1


# ---------------------------------------------------------------- общее


def _make_esptool(args) -> Esptool:
    return Esptool(binary=args.esptool)


def _collect_ports(args) -> list[tuple[str, str]]:
    """(имя, порт) для --all: реестр узлов либо все найденные serial-порты."""
    registry = nodes_mod.load_registry(args.nodes_file)
    if registry:
        return [(n.name, n.port) for n in registry.values()]
    return [(p.device, p.device) for p in list_serial_ports()
            if p.device.startswith(("/dev/ttyACM", "/dev/ttyUSB"))]


def _resolve_targets(args) -> list[tuple[str, str]]:
    """Узлы из аргументов: --all либо список имён/портов."""
    registry = nodes_mod.load_registry(args.nodes_file)
    if getattr(args, "all", False):
        targets = _collect_ports(args)
        if not targets:
            raise nodes_mod.NodeError("--all: нет ни узлов в реестре, ни serial-портов")
        return targets
    names = getattr(args, "nodes", None) or ([args.node] if getattr(args, "node", None) else [])
    if not names:
        raise nodes_mod.NodeError("укажите узел (имя/порт) или --all")
    return [(name, nodes_mod.resolve_node(name, registry)) for name in names]


def _resolve_defs(args) -> list[nodes_mod.NodeDef]:
    """Узлы из аргументов: --all либо список имён/портов/адресов.

    В отличие от _resolve_targets, возвращает полные описания (serial-порт
    и/или host HTTP API) — для сетевых операций (reboot/ota/flash).
    """
    registry = nodes_mod.load_registry(args.nodes_file)
    if getattr(args, "all", False):
        defs = nodes_mod.all_nodes(registry)
        if defs:
            return defs
        ports = [p.device for p in list_serial_ports()
                 if p.device.startswith(("/dev/ttyACM", "/dev/ttyUSB"))]
        if not ports:
            raise nodes_mod.NodeError("--all: нет ни узлов в реестре, ни serial-портов")
        return [nodes_mod.NodeDef(name=p, port=p) for p in ports]
    names = getattr(args, "nodes", None) or ([args.node] if getattr(args, "node", None) else [])
    if not names:
        raise nodes_mod.NodeError("укажите узел (имя/порт/адрес) или --all")
    return [nodes_mod.resolve_target(name, registry) for name in names]


def _progress_printer():
    """Колбэк on_progress(доля, стадия) -> строки статуса в stdout.

    Строка печатается при смене стадии и каждые ~5% — не засоряя вывод.
    """
    state = {"stage": "", "pct": -5}

    def cb(fraction: float, stage: str) -> None:
        pct = max(0, min(100, int(fraction * 100)))
        if stage != state["stage"] or pct >= state["pct"] + 5 or pct >= 100:
            state["stage"] = stage
            state["pct"] = pct
            print(f"  [{stage}] {pct}%")

    return cb


def _log_printer():
    """Колбэк on_log(строка) -> строки статуса в stdout (по мере появления)."""
    return lambda line: print("  " + line)


# ---------------------------------------------------------------- doctor


def cmd_doctor(args) -> int:
    report = doctor_mod.collect(probe=not args.no_probe,
                                probe_timeout=args.probe_timeout)
    print(doctor_mod.format_report(report))
    return 0


# ---------------------------------------------------------------- discover


def cmd_discover(args) -> int:
    try:
        targets = _resolve_targets(args)
    except nodes_mod.NodeError as e:
        return _fail(str(e))
    esptool = _make_esptool(args)
    for name, port in targets:
        info = discover_mod.discover_port(port, esptool=esptool,
                                          use_http=bool(args.http),
                                          http_host=args.http if args.http not in (None, True) else None)
        print(discover_mod.format_node(info))
        print()
    return 0


# ---------------------------------------------------------------- flash


def cmd_flash(args) -> int:
    try:
        defs = _resolve_defs(args)
    except nodes_mod.NodeError as e:
        return _fail(str(e))
    esptool = _make_esptool(args)
    failed = 0
    for node in defs:
        print(f"== прошивка {node.name} ({node.port or node.host}) ==")
        try:
            result = remote.flash_node(
                node, fw=args.fw, variant=args.variant, via=args.via,
                erase=not args.no_erase, esptool=esptool,
                release_root=Path(args.release_root) if args.release_root else None,
                host=args.http, timeout=args.timeout, wait=not args.no_wait,
                down_timeout=args.down_timeout, up_timeout=args.up_timeout,
                on_log=_log_printer(), on_progress=_progress_printer())
        except (EsptoolError, OSError, remote.RemoteError) as e:
            print(f"  ошибка: {e}")
            failed += 1
            continue
        if not result.ok:
            failed += 1
            continue
        if args.provision:
            if result.method == "serial" and node.port:
                # одна команда: после прошивки применить настройки по умолчанию
                try:
                    secret = db_params.load_secret()
                except (OSError, db_params.ParamError) as e:
                    print(f"  ошибка секрета: {e}")
                    failed += 1
                    continue
                settings = db_params.fleet_defaults(secret)
                prov = provision_mod.provision_nvs(node.port, settings, esptool=esptool)
                for line in prov.log:
                    print("  " + line)
                print(f"  provision: {'ok' if prov.ok else 'FAIL'}")
                if not prov.ok:
                    failed += 1
            else:
                print("  provision: пропущено (HTTP OTA настройки не трогает)")
        print()
    return 1 if failed else 0


# ---------------------------------------------------------------- ota


def cmd_ota(args) -> int:
    if args.via == "blimpnet":
        return _cmd_ota_blimpnet(args)
    try:
        defs = _resolve_defs(args)
    except nodes_mod.NodeError as e:
        return _fail(str(e))
    esptool = _make_esptool(args)
    failed = 0
    for node in defs:
        print(f"== ota {node.name} ({node.port or node.host}) ==")
        try:
            result = remote.ota_node(
                node, fw=args.fw, variant=args.variant, via=args.via,
                esptool=esptool,
                release_root=Path(args.release_root) if args.release_root else None,
                host=args.http, timeout=args.timeout, wait=not args.no_wait,
                down_timeout=args.down_timeout, up_timeout=args.up_timeout,
                on_log=_log_printer(), on_progress=_progress_printer())
        except (EsptoolError, OSError, remote.RemoteError) as e:
            print(f"  ошибка: {e}")
            failed += 1
            continue
        detail = f"  итог: {'ok' if result.ok else 'FAIL'}"
        if result.ok:
            detail += f", транспорт: {result.method}"
            if result.bytes_sent:
                detail += f", отправлено {result.bytes_sent} байт"
            if result.version_after:
                detail += f", версия: {result.version_before or '?'} -> {result.version_after}"
            if not result.verified and not args.no_wait:
                detail += " (перезагрузка не подтверждена)"
        print(detail)
        if not result.ok:
            failed += 1
        print()
    return 1 if failed else 0


# ---------------------------------------------------------------- reboot


def cmd_reboot(args) -> int:
    try:
        defs = _resolve_defs(args)
    except nodes_mod.NodeError as e:
        return _fail(str(e))
    failed = 0
    for node in defs:
        host = args.http or node.host
        print(f"== reboot {node.name} ({host or node.port or '?'}) ==")
        if not host:
            print("  ошибка: адрес HTTP API неизвестен — перезагрузка по HTTP "
                  "работает, когда узел в Wi-Fi режиме; задайте host в nodes.csv "
                  "или укажите --http HOST")
            failed += 1
            print()
            continue
        result = remote.reboot_node(
            host, timeout=args.timeout, wait=args.wait,
            down_timeout=args.down_timeout, up_timeout=args.up_timeout,
            on_log=_log_printer(), on_progress=_progress_printer())
        if not result.ok or (args.wait and not result.verified):
            failed += 1
        print()
    return 1 if failed else 0


# ---------------------------------------------------------------- provision


def _build_settings(args) -> dict:
    """Настройки: defaults (+секрет) <- --params csv <- key=value."""
    secret = None
    if not args.no_secret:
        try:
            secret = db_params.load_secret(args.secret_file)
        except FileNotFoundError:
            return _fail_exit(f"нет файла секрета: {args.secret_file or db_params.DEFAULT_SECRET_FILE}")
        except db_params.ParamError as e:
            return _fail_exit(str(e))
    settings = db_params.fleet_defaults(secret)
    if args.params:
        try:
            settings.update(db_params.load_params_csv(args.params))
        except (db_params.ParamError, OSError) as e:
            return _fail_exit(str(e))
    if args.kv:
        try:
            settings.update(db_params.parse_kv(args.kv))
        except db_params.ParamError as e:
            return _fail_exit(str(e))
    return settings


def _fail_exit(msg: str):
    raise ValueError(msg)


def cmd_provision(args) -> int:
    try:
        targets = _resolve_targets(args)
    except nodes_mod.NodeError as e:
        return _fail(str(e))
    try:
        settings = _build_settings(args)
    except ValueError as e:
        return _fail(str(e))
    esptool = _make_esptool(args)

    shown = db_params.redact(settings)
    print("применяемые настройки:")
    for key in db_params.PARAM_SPECS:
        if key in shown:
            print(f"  {key:15} = {shown[key]}")
    print()

    failed = 0
    for name, port in targets:
        print(f"== provision {name} ({port}) via {args.via} ==")
        if args.via == "http":
            result = provision_mod.provision_http(port, settings)
        else:
            result = provision_mod.provision_nvs(port, settings, esptool=esptool,
                                                 verify=not args.no_verify)
        for line in result.log:
            print("  " + line)
        print(f"  итог: {'ok' if result.ok else 'FAIL'}"
              + (" (проверено чтением)" if result.verified else ""))
        if not result.ok:
            failed += 1
        print()
    return 1 if failed else 0


# ---------------------------------------------------------------- monitor


def cmd_monitor(args) -> int:
    try:
        port = nodes_mod.resolve_node(args.node, nodes_mod.load_registry(args.nodes_file))
    except nodes_mod.NodeError as e:
        return _fail(str(e))
    try:
        ser = _open_checked(port, args.baud)
    except RuntimeError as e:
        return _fail(str(e))
    try:
        monitor_mod.run_monitor(ser, duration=args.duration, interval=args.interval)
    finally:
        ser.close()
    return 0


# ---------------------------------------------------------------- link-test


def cmd_link_test(args) -> int:
    try:
        registry = nodes_mod.load_registry(args.nodes_file)
        ports = _collect_ports(args)
        if args.a:
            port_a = args.a
        elif "gnd" in registry:
            port_a = registry["gnd"].port
        elif ports:
            port_a = ports[0][1]
        else:
            return _fail("нет узла A: укажите --a PORT")
        port_b = args.b
        if not port_b:
            others = [p for _, p in ports if p != port_a]
            if not others:
                return _fail("нет второго узла: укажите --b PORT")
            port_b = others[0]
    except nodes_mod.NodeError as e:
        return _fail(str(e))

    try:
        ser_a = _open_checked(port_a, args.baud)
        ser_b = _open_checked(port_b, args.baud)
    except RuntimeError as e:
        return _fail(str(e))
    try:
        report = linktest.run_link_test(
            ser_a, ser_b, frames=args.frames, gap_s=args.gap_ms / 1000.0,
            drain_s=args.drain, min_delivery=args.min_delivery / 100.0,
            max_latency_ms=args.max_latency)
    finally:
        ser_a.close()
        ser_b.close()
    print(f"A = {port_a}, B = {port_b}")
    print(report.format())
    return 0 if report.passed else 1


# ---------------------------------------------------------------- cmd


def cmd_cmd(args) -> int:
    if args.action != "raw":
        return _fail(f"неизвестное действие {args.action!r} (поддерживается: raw)")
    try:
        port = nodes_mod.resolve_node(args.node, nodes_mod.load_registry(args.nodes_file))
        data = rawcmd.parse_data(args.data, as_hex=args.hex)
    except (nodes_mod.NodeError, rawcmd.CmdError) as e:
        return _fail(str(e))
    try:
        ser = _open_checked(port, args.baud)
    except RuntimeError as e:
        return _fail(str(e))
    try:
        response = rawcmd.run_raw(ser, data, wait_s=args.wait)
    finally:
        ser.close()
    print(f"отправлено {len(data)} байт, получено {len(response)} байт")
    if response:
        print(rawcmd.hexdump(response))
    return 0 if response else 1


# ---------------------------------------------------------------- web


def cmd_web(args) -> int:
    """Веб-интерфейс: тот же бэкенд (ядро), что и CLI, поверх HTTP."""
    from web import backend as web_backend  # лениво: web.backend импортирует cli
    from web import server as web_server

    backend = web_backend.RealBackend(
        esptool_binary=args.esptool,
        release_root=Path(args.release_root) if args.release_root else None,
        nodes_file=args.nodes_file, baud=args.baud)
    return web_server.run_server(args.host, args.port, backend)


# ---------------------------------------------------------------- ota (blimpnet)


def _cmd_ota_blimpnet(args) -> int:
    """Прошивка узла по воздуху через шлюз-соседа (blimpnet FILE_*).

    node — node id цели (напр. 0x0011), --gateway — порт шлюза (узел на USB
    с нашей прошивкой), --fw — файл образа .bin.
    """
    import ota as ota_mod

    if not args.gateway or not args.node:
        print("для --via blimpnet нужны node (id цели) и --gateway (порт шлюза)",
              file=sys.stderr)
        return 2
    try:
        target = int(args.node, 0)
    except ValueError:
        print(f"для --via blimpnet node — это node id цели (напр. 0x0011), "
              f"получено: {args.node}", file=sys.stderr)
        return 2
    image = Path(args.fw).read_bytes()
    try:
        ota_mod.ota_update(args.gateway, target, image,
                           log=lambda m: print(m, flush=True))
    except ota_mod.OtaError as e:
        print(f"  ошибка: {e}")
        return 1
    print("  итог: ok, узел перезагрузится")
    return 0


# ---------------------------------------------------------------- argparse


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="fleet",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--esptool", default=None, help="путь к esptool (или $FLEET_ESPTOOL)")
    ap.add_argument("--release-root", default=None,
                    help="каталог релиза DroneBridge (по умолчанию /tmp/dbesp32)")
    ap.add_argument("--nodes-file", default=None,
                    help="реестр узлов nodes.csv (по умолчанию tools/fleet/nodes.csv)")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                    help=f"baud serial-порта узла (по умолчанию {DEFAULT_BAUD})")

    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("doctor", help="состояние usbipd/портов, живые/мёртвые порты, рекомендации")
    p.add_argument("--no-probe", action="store_true", help="не проверять порты открытием")
    p.add_argument("--probe-timeout", type=float, default=10.0)
    p.set_defaults(func=cmd_doctor)

    p = sub.add_parser("discover", help="обнаружить узлы: чип/MAC, прошивка/режим/настройки")
    p.add_argument("nodes", nargs="*", help="узлы (имена/порты); без них — --all")
    p.add_argument("--all", action="store_true", help="все узлы реестра/порты")
    p.add_argument("--http", nargs="?", const=True, default=None,
                   metavar="HOST", help="допросить HTTP API узла (Wi-Fi режим)")
    p.set_defaults(func=cmd_discover)

    p = sub.add_parser("flash", help="полная прошивка узла: erase + write_flash (чип определяется сам; serial, serial-over-IP или HTTP OTA)")
    p.add_argument("node", nargs="?", help="узел (имя/порт/адрес)")
    p.add_argument("--all", action="store_true", help="все узлы реестра/порты")
    p.add_argument("--fw", default="dronebridge",
                   help="'dronebridge' (релиз) или путь к каталогу с бинарями")
    p.add_argument("--variant", default=None,
                   help="вариант релиза (по умолчанию — имя чипа, напр. esp32s3)")
    p.add_argument("--no-erase", action="store_true", help="не стирать flash перед записью")
    p.add_argument("--via", choices=("auto", "serial", "http"), default="auto",
                   help="транспорт: auto (по возможностям узла), serial (USB/UART или "
                        "serial-over-IP), http (OTA узла в сети)")
    p.add_argument("--http", default=None, metavar="HOST",
                   help="адрес HTTP API узла (иначе — host из реестра)")
    p.add_argument("--timeout", type=float, default=300.0,
                   help="таймаут HTTP OTA-загрузки, с")
    p.add_argument("--no-wait", action="store_true",
                   help="не ждать перезагрузки узла после HTTP OTA")
    p.add_argument("--down-timeout", type=float, default=15.0,
                   help="сколько ждать «узел ушёл на перезагрузку», с")
    p.add_argument("--up-timeout", type=float, default=30.0,
                   help="сколько ждать возвращения узла после перезагрузки, с")
    p.add_argument("--provision", action="store_true",
                   help="после прошивки сразу применить настройки по умолчанию (одна команда для новой точки)")
    p.set_defaults(func=cmd_flash)

    p = sub.add_parser("ota", help="OTA-обновление прошивки узла по сети без USB (настройки сохраняются)")
    p.add_argument("node", nargs="?", help="узел (имя/порт/адрес)")
    p.add_argument("--all", action="store_true", help="все узлы реестра/порты")
    p.add_argument("--fw", default="dronebridge",
                   help="'dronebridge' (релиз), путь к app-образу .bin или каталогу с бинарями")
    p.add_argument("--variant", default=None,
                   help="вариант релиза (по умолчанию — имя чипа)")
    p.add_argument("--via", choices=("auto", "serial", "http", "blimpnet"),
                   default="auto",
                   help="транспорт: auto, serial (serial-over-IP/USB без стирания), "
                        "http (OTA) или blimpnet (по воздуху через шлюз-соседа)")
    p.add_argument("--gateway", default=None, metavar="PORT",
                   help="для --via blimpnet: порт шлюза (узел на USB с нашей "
                        "прошивкой); node — node id цели (напр. 0x0011)")
    p.add_argument("--http", default=None, metavar="HOST",
                   help="адрес HTTP API узла (иначе — host из реестра)")
    p.add_argument("--timeout", type=float, default=300.0,
                   help="таймаут HTTP OTA-загрузки, с")
    p.add_argument("--no-wait", action="store_true",
                   help="не ждать перезагрузки узла после обновления")
    p.add_argument("--down-timeout", type=float, default=15.0,
                   help="сколько ждать «узел ушёл на перезагрузку», с")
    p.add_argument("--up-timeout", type=float, default=30.0,
                   help="сколько ждать возвращения узла после перезагрузки, с")
    p.set_defaults(func=cmd_ota)

    p = sub.add_parser("reboot", help="удалённая перезагрузка узла через его HTTP API (без USB)")
    p.add_argument("node", nargs="?", help="узел (имя/адрес)")
    p.add_argument("--all", action="store_true", help="все узлы реестра")
    p.add_argument("--http", default=None, metavar="HOST",
                   help="адрес HTTP API узла (иначе — host из реестра)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="таймаут HTTP-запроса, с")
    p.add_argument("--wait", dest="wait", action="store_true", default=True,
                   help="дождаться перезагрузки (узел пропал и вернулся)")
    p.add_argument("--no-wait", dest="wait", action="store_false",
                   help="не ждать перезагрузки")
    p.add_argument("--down-timeout", type=float, default=15.0,
                   help="сколько ждать «узел ушёл на перезагрузку», с")
    p.add_argument("--up-timeout", type=float, default=30.0,
                   help="сколько ждать возвращения узла после перезагрузки, с")
    p.set_defaults(func=cmd_reboot)

    p = sub.add_parser("provision", help="применить настройки без веб-морды (NVS-образ или HTTP)")
    p.add_argument("node", nargs="?", help="узел (имя/порт)")
    p.add_argument("--all", action="store_true", help="все узлы реестра/порты (одинаковые настройки)")
    p.add_argument("--set", dest="kv", action="append", default=[], metavar="key=value",
                   help="настройка, напр.: --set esp32_mode=espnow_gnd --set baud=57600")
    p.add_argument("--params", default=None, metavar="FILE.csv",
                   help="настройки из CSV (формат db_params.csv релиза)")
    p.add_argument("--via", choices=("nvs", "http"), default="nvs",
                   help="способ: nvs (образ в раздел настроек) или http (POST /api/settings)")
    p.add_argument("--no-verify", action="store_true", help="не читать раздел обратно после записи")
    p.add_argument("--no-secret", action="store_true", help="не подставлять секрет ESP-NOW по умолчанию")
    p.add_argument("--secret-file", default=None,
                   help=f"файл секрета (по умолчанию {db_params.DEFAULT_SECRET_FILE})")
    p.set_defaults(func=cmd_provision)

    p = sub.add_parser("monitor", help="снять трафик узла: MAVLink/CRSF статистика, LQ")
    p.add_argument("node", help="узел (имя/порт)")
    p.add_argument("--duration", type=float, default=None, help="секунды (по умолчанию до Ctrl+C)")
    p.add_argument("--interval", type=float, default=2.0, help="период строк статистики")
    p.set_defaults(func=cmd_monitor)

    p = sub.add_parser("link-test", help="тест эфира: кадры A->B и B->A, отчёт pass/fail")
    p.add_argument("--a", default=None, help="порт узла A (по умолчанию 'gnd' из реестра)")
    p.add_argument("--b", default=None, help="порт узла B (по умолчанию — первый свободный)")
    p.add_argument("--frames", type=int, default=50, help="кадров в каждую сторону")
    p.add_argument("--gap-ms", type=float, default=20.0, help="пауза между кадрами, мс")
    p.add_argument("--drain", type=float, default=1.0, help="время дослушивания хвоста, с")
    p.add_argument("--min-delivery", type=float, default=90.0, help="порог доставки, %%")
    p.add_argument("--max-latency", type=float, default=1000.0, help="порог задержки, мс")
    p.set_defaults(func=cmd_link_test)

    p = sub.add_parser("cmd", help="сырой вывод в узел для отладки")
    p.add_argument("node", help="узел (имя/порт)")
    p.add_argument("action", help="действие: raw")
    p.add_argument("data", help="данные: текст или hex (с --hex)")
    p.add_argument("--hex", action="store_true", help="трактовать данные как hex")
    p.add_argument("--wait", type=float, default=2.0, help="ждать ответ, с")
    p.set_defaults(func=cmd_cmd)

    p = sub.add_parser("web", help="веб-интерфейс управления сетью (локальный HTTP-сервер)")
    p.add_argument("--host", default="127.0.0.1",
                   help="адрес сервера (по умолчанию 127.0.0.1)")
    p.add_argument("--port", type=int, default=8080,
                   help="порт сервера (по умолчанию 8080)")
    p.set_defaults(func=cmd_web)


    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
