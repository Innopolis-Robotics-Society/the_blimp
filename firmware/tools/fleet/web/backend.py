"""Бэкенд веб-интерфейса fleet: общий интерфейс поверх ядра CLI.

Веб-слой НЕ запускает CLI как subprocess и не парсит его вывод — он вызывает
те же функции ядра, что и CLI: discover, flasher, provision, monitor,
linktest, rawcmd, doctor, db_params. Долгие операции (flash/provision/
link-test/discover) выполняются в фоновых потоках как «работы» (Job) с
инкрементальным логом — браузер дочитывает лог по мере появления строк.

Два бэкенда с одинаковым интерфейсом:
  RealBackend  — реальные узлы (esptool/serial); порты открываются только
                 после безопасной проверки (safeio.open_checked);
  FakeBackend  — тестовая фикстура: синтетические узлы/трафик (только тесты)
                 (настоящие MAVLink/CRSF-кадры через mavframes/crsf),
                 симуляция прошивки/провижининга/эфирного теста.

D4 (issue #29): поверх карты флота — реестр SysID (web/sysid.py, агрегация
наблюдений из монитора/внешнего feed по источникам) и журнал событий
(web/eventlog.py: роли, потеря/восстановление связи, команды оператора,
полученные статусы). Роли ACTIVE/STANDBY живут в FleetMap (не дублируются).

D3 (issue #28): миссии из браузера (web/mission.py) — клик точек -> заливка
через MissionTransport -> выполнение -> статус/прогресс. Исполнитель в e2e
«в симе» — настоящий сим-контур (web/simrunner.py: mission_host поверх
scenario_loop::Vehicle + WaypointMission); кинематическая фикстура (SimVehicle)
— юнит-фикстура. Заливка на реальный FC (MAVLink MISSION) — точка расширения
D3-перехода, сейчас транспорт миссий только в сим-контуре (FakeBackend).
"""

from __future__ import annotations

import contextlib
import io
import math
import struct
import threading
import time

import nodeconsole as nodeconsole_mod
import crsf
import db_params
import doctor as doctor_mod
import discover as discover_mod
import flasher
import linktest
import mavframes
import monitor as monitor_mod
import nodes as nodes_mod
import provision as provision_mod
import rawcmd
import safeio
from esptool_client import ChipInfo, Esptool
from web import eventlog, fleetmap
from web import mission as mission_mod
from web import sysid as sysid_mod


class BackendError(Exception):
    """Ошибка запроса пользователя (400 в HTTP API)."""


# ---------------------------------------------------------------- работы (Job)


class Job:
    """Фоновая работа с инкрементальным логом (потокобезопасна)."""

    def __init__(self, kind: str, target: str):
        self.id = f"j{next(_JOB_COUNTER)}"
        self.kind = kind          # discover | flash | provision | link-test
        self.target = target
        self.status = "running"   # running | done | error
        self.result: dict | None = None
        self.created = time.time()
        self.finished: float | None = None
        self._log: list[str] = []
        self._lock = threading.Lock()

    def emit(self, line: str) -> None:
        with self._lock:
            self._log.append(line)

    def finish(self, status: str = "done", result: dict | None = None) -> None:
        with self._lock:
            self.status = status
            self.result = result
            self.finished = time.time()

    def snapshot(self, after: int = 0) -> dict:
        """Состояние работы + новые строки лога начиная с позиции after."""
        with self._lock:
            return {
                "id": self.id, "kind": self.kind, "target": self.target,
                "status": self.status, "result": self.result,
                "created": self.created, "finished": self.finished,
                "log": list(self._log[after:]), "after": len(self._log),
            }


_JOB_COUNTER = iter(range(1, 1_000_000))


class JobRunner:
    """Реестр работ + запуск в фоновых потоках (демоны)."""

    def __init__(self, on_start=None) -> None:
        self._jobs: dict[str, Job] = {}
        self._lock = threading.Lock()
        self._on_start = on_start  # колбэк (kind, target) — журнал событий

    def start(self, kind: str, target: str, work) -> Job:
        """work(job) -> dict | None — тело работы; исключение = status=error."""
        job = Job(kind, target)
        with self._lock:
            self._jobs[job.id] = job
        if self._on_start is not None:
            self._on_start(kind, target)

        def run() -> None:
            try:
                job.finish("done", work(job) or {})
            except Exception as e:  # noqa: BLE001 — все ошибки уходят в лог работы
                job.emit(f"ошибка: {e}")
                job.finish("error", {"error": str(e)})

        threading.Thread(target=run, daemon=True).start()
        return job

    def get(self, job_id: str) -> Job:
        with self._lock:
            job = self._jobs.get(job_id)
        if job is None:
            raise BackendError(f"нет работы {job_id!r}")
        return job


# ---------------------------------------------------------------- общие помощники


# Группы параметров для формы настроек (порядок показа)
PARAM_GROUPS: list[tuple[str, list[str]]] = [
    ("Wi-Fi / ESP-NOW", ["ssid", "wifi_pass", "espnow_secret", "esp32_mode",
                         "wifi_chan", "wifi_en_gn", "ant_use_ext",
                         "espnow_air2air", "radio_dis_onarm", "rep_rssi_dbm"]),
    ("IP / сеть", ["ap_ip", "ip_sta", "ip_sta_gw", "ip_sta_netmsk",
                   "udp_client_ip", "udp_client_port", "wifi_hostname"]),
    ("Serial / UART", ["baud", "proto", "gpio_tx", "gpio_rx", "gpio_rts",
                       "gpio_cts", "rts_thresh", "trans_pack_size",
                       "serial_timeout", "ltm_per_packet"]),
]

SECRET_KEYS = ("wifi_pass", "espnow_secret")

_ENUM_OPTIONS = {
    "esp32_mode": db_params.ESP32_MODES,
    "proto": db_params.SERIAL_PROTOS,
}


def param_specs() -> list[dict]:
    """Спецификации NVS-параметров для формы (с группами и enum-опциями)."""
    out = []
    for group, keys in PARAM_GROUPS:
        for key in keys:
            spec = db_params.PARAM_SPECS[key]
            item = {
                "key": key, "group": group, "encoding": spec.encoding,
                "mav_name": spec.mav_name, "default": spec.default,
                "min": spec.min, "max": spec.max,
                "secret": key in SECRET_KEYS,
            }
            if key in _ENUM_OPTIONS:
                item["options"] = [{"value": v, "name": n}
                                   for n, v in sorted(_ENUM_OPTIONS[key].items(),
                                                      key=lambda kv: kv[1])]
            out.append(item)
    return out


def validate_settings(form: dict) -> dict:
    """Поля формы -> типизированные переопределения поверх fleet_defaults.

    Пустое значение = «не менять» (оставить значение по умолчанию).
    Неизвестный ключ / неверное значение -> BackendError.
    """
    out: dict = {}
    for key, raw in form.items():
        if key not in db_params.PARAM_SPECS:
            raise BackendError(f"неизвестный параметр {key!r}")
        if raw is None or str(raw) == "":
            continue
        try:
            out[key] = db_params.parse_value(key, raw)
        except db_params.ParamError as e:
            raise BackendError(str(e)) from e
    return out


def build_settings(overrides: dict, secret_file: str | None = None) -> dict:
    """Настройки для provision: fleet_defaults(секрет) + переопределения формы.

    Та же логика, что у CLI (`cli._build_settings`, --set key=value).
    """
    try:
        secret = db_params.load_secret(secret_file)
    except FileNotFoundError:
        secret = None
    except db_params.ParamError as e:
        raise BackendError(str(e)) from e
    settings = db_params.fleet_defaults(secret)
    for key, value in overrides.items():
        settings[key] = db_params.validate(key, value)
    return settings


def _ms(value: float) -> float | None:
    """NaN -> None (JSON не переносит NaN)."""
    return None if value is None or math.isnan(value) else round(value, 2)


def report_to_dict(report: linktest.LinkReport) -> dict:
    """LinkReport -> JSON-словарь (для API)."""
    directions = []
    for d in (report.a2b, report.b2a):
        directions.append({
            "direction": d.direction, "sent": d.sent, "received": d.received,
            "lost": d.lost, "delivery": round(d.delivery, 4),
            "min_ms": _ms(d.min_ms), "avg_ms": _ms(d.avg_ms),
            "max_ms": _ms(d.max_ms),
        })
    return {
        "passed": report.passed, "directions": directions,
        "min_delivery": report.min_delivery,
        "max_latency_ms": report.max_latency_ms,
    }


def node_summary(name: str, port: str, chip: ChipInfo | None,
                 settings: dict | None, http_info: dict | None,
                 errors: list[str]) -> dict:
    """Сводка по узлу для дашборда/списков (общая для обоих бэкендов)."""
    def g(d: dict | None, key: str, default=None):
        return d.get(key, default) if d else default

    firmware = ""
    if http_info:
        firmware = (f"{g(http_info, 'major_version')}.{g(http_info, 'minor_version')}"
                    f".{g(http_info, 'patch_version')} (build {g(http_info, 'db_build_version')})")
    mode = g(settings, "esp32_mode")
    proto = g(settings, "proto")
    return {
        "name": name, "port": port,
        "chip": (chip.chip_pretty or chip.chip) if chip else "",
        "chip_id": chip.chip_id if chip else "",
        "mac": chip.mac if chip else "",
        "firmware": firmware,
        "mode": db_params.MODE_NAMES.get(mode, "") if isinstance(mode, int) else "",
        "mode_code": mode if isinstance(mode, int) else None,
        "proto": db_params.PROTO_NAMES.get(proto, "") if isinstance(proto, int) else "",
        "baud": g(settings, "baud"),
        "online": chip is not None,
        "errors": list(errors),
        "link": "usb",
    }


def air_summary(name: str, via: str, nb: dict) -> dict:
    """Сводка по узлу, доступному только по эфиру blimpnet (через соседа)."""
    out = node_summary(name, None, None, None, None, [])
    out.update({
        "firmware": f"blimpnet fw {nb['app_ver']}",
        "proto": "blimpnet",
        "online": nb["last_seen_ms"] < nodeconsole_mod.ONLINE_LAST_SEEN_MS,
        "link": "espnow", "via": via,
        "node_id": nb["node_id"], "role": nb["role"], "hops": nb["hops"],
    })
    return out


class _MonitorHandle:
    """Запущенный монитор: поток + статистика + событие остановки."""

    def __init__(self, target: str):
        self.target = target
        self.stats = monitor_mod.MonitorStats()
        self.stop = threading.Event()
        self.error = ""
        self.thread: threading.Thread | None = None
        self.ser = None
        self.fleet_tb: int | None = None  # dedup трека карты по time_boot_ms
        self.sysid_parser = mavframes.MavlinkParser()  # адаптер SysID (D4)

    def state(self) -> dict:
        out = {"running": not self.stop.is_set(),
               "target": self.target, "error": self.error}
        out.update(self.stats.to_dict())
        return out


class Backend:
    """Интерфейс бэкенда (реализуют RealBackend и FakeBackend)."""

    def __init__(self, now=None, event_limit: int = eventlog.DEFAULT_LIMIT,
                 mission_transport: mission_mod.MissionTransport | None = None):
        # now — инжектируемые часы (тесты: FakeClock); None = штатные часы:
        # возрасты данных — monotonic, таймстампы журнала — wall-clock.
        clock = now if now is not None else time.monotonic
        self.jobs = JobRunner(on_start=self._job_event)
        self.fleet = fleetmap.FleetMap(now=clock)
        self.sysids = sysid_mod.SysIdRegistry(now=clock)
        self.missions = mission_mod.MissionManager(
            mission_transport or mission_mod.UnsupportedMissionTransport())
        self.events = eventlog.EventLog(
            limit=event_limit, now=now if now is not None else time.time)
        self._monitor: _MonitorHandle | None = None
        self._mon_lock = threading.Lock()
        self._refreshed_at: float | None = None

    # -- узлы
    def status(self) -> dict:  # pragma: no cover - абстрактный
        raise NotImplementedError

    def list_nodes(self) -> list[dict]:  # pragma: no cover
        raise NotImplementedError

    def start_refresh(self) -> Job:  # pragma: no cover
        raise NotImplementedError

    def node_detail(self, target: str) -> dict:  # pragma: no cover
        raise NotImplementedError

    # -- операции
    def start_flash(self, target: str, opts: dict) -> Job:  # pragma: no cover
        raise NotImplementedError

    def start_provision(self, target: str, settings: dict, opts: dict) -> Job:  # pragma: no cover
        raise NotImplementedError

    def start_link_test(self, a: str, b: str, opts: dict) -> Job:  # pragma: no cover
        raise NotImplementedError

    def run_command(self, argv: list[str]) -> tuple[int, str]:  # pragma: no cover
        raise NotImplementedError

    # -- монитор (общая обвязка, генерацию байтов даёт бэкенд)
    def monitor_start(self, target: str) -> None:
        with self._mon_lock:
            if self._monitor is not None and not self._monitor.stop.is_set():
                raise BackendError("монитор уже запущен — сначала остановите")
            handle = _MonitorHandle(target)
            self._monitor = handle
        try:
            self._monitor_open(handle)
        except Exception:
            with self._mon_lock:
                self._monitor = None
            raise
        handle.thread = threading.Thread(target=self._monitor_loop, args=(handle,),
                                         daemon=True)
        handle.thread.start()
        self._log_event("command", f"монитор: старт ({target})", target)

    def monitor_stop(self) -> None:
        with self._mon_lock:
            handle = self._monitor
        if handle is None:
            return
        handle.stop.set()
        if handle.thread is not None:
            handle.thread.join(timeout=3.0)
        self._monitor_close(handle)
        self._log_event("command", f"монитор: остановлен ({handle.target})",
                        handle.target)

    def monitor_state(self) -> dict:
        with self._mon_lock:
            handle = self._monitor
        if handle is None:
            return {"running": False, "target": "", "error": "",
                    "elapsed": 0.0, "bytes_total": 0, "bytes_per_sec": 0.0,
                    "mav_frames": {}, "crsf_frames": {}, "link_stats": None,
                    "telemetry": {}, "mav_bad_crc": 0, "crsf_bad_crc": 0}
        return handle.state()

    def _monitor_open(self, handle: _MonitorHandle) -> None:  # pragma: no cover
        raise NotImplementedError

    def _monitor_loop(self, handle: _MonitorHandle) -> None:  # pragma: no cover
        raise NotImplementedError

    def _monitor_close(self, handle: _MonitorHandle) -> None:  # pragma: no cover
        raise NotImplementedError

    # -- карта флота (общая обвязка; источник позиций — бэкенд/телеметрия)

    def fleet_state(self) -> dict:
        """Снимок карты флота: якоря UWB, треки, статусы/роли (метры)."""
        self._fleet_feed()
        self._flush_model_events()
        return self.fleet.snapshot()

    def fleet_configure(self, cfg: dict) -> None:
        """Настройки карты (по ключам): hall | anchors | track_limit."""
        try:
            for key, value in cfg.items():
                if key == "hall":
                    self.fleet.set_hall(value)
                elif key == "anchors":
                    self.fleet.set_anchors(value)
                elif key == "track_limit":
                    self.fleet.set_track_limit(value)
                else:
                    raise BackendError(
                        f"неизвестное поле {key!r} (hall | anchors | track_limit)")
        except fleetmap.FleetMapError as e:
            raise BackendError(str(e)) from e
        if cfg:
            self._log_event("command", f"конфигурация карты: {', '.join(sorted(cfg))}")
        self._flush_model_events()

    def fleet_role(self, target: str, role) -> None:
        """Назначить роль аппарату: ACTIVE | STANDBY | null («нет данных»)."""
        if not target:
            raise BackendError("не указан аппарат")
        try:
            self.fleet.set_role(target, role)
        except fleetmap.FleetMapError as e:
            raise BackendError(str(e)) from e
        self._flush_model_events()

    def fleet_report(self, target: str, x, y, z=0.0) -> None:
        """Позиция аппарата извне (мост/сим-feed) — минимальный адаптер приёма."""
        try:
            self.fleet.report(target, x, y, z)
        except fleetmap.FleetMapError as e:
            raise BackendError(str(e)) from e
        self._flush_model_events()

    def _fleet_feed(self) -> None:
        """Подкачка позиций в карту перед снимком (по умолчанию — не нужна)."""
        pass

    # -- миссии (D3: клик точек -> заливка -> выполнение)

    def mission_points(self, target: str, points) -> dict:
        """Список точек миссии (замена: правки/удаление/очистка) -> снимок."""
        try:
            out = self.missions.set_points(target, points)
        except mission_mod.MissionError as e:
            raise BackendError(str(e)) from e
        self._flush_model_events()
        return out

    def mission_upload(self, target: str) -> dict:
        """Залить миссию аппарату (через MissionTransport) -> снимок."""
        try:
            out = self.missions.upload(target)
        except mission_mod.MissionError as e:
            raise BackendError(str(e)) from e
        self._flush_model_events()
        return out

    def mission_start(self, target: str) -> dict:
        """Начать выполнение залитой миссии -> снимок."""
        try:
            out = self.missions.start(target)
        except mission_mod.MissionError as e:
            raise BackendError(str(e)) from e
        self._flush_model_events()
        return out

    def mission_cancel(self, target: str) -> dict:
        """Отменить миссию -> снимок."""
        try:
            out = self.missions.cancel(target)
        except mission_mod.MissionError as e:
            raise BackendError(str(e)) from e
        self._flush_model_events()
        return out

    def mission_state(self) -> list[dict]:
        """Снимок всех миссий: точки, состояние, текущая точка (прогресс)."""
        self._flush_model_events()
        return self.missions.snapshot()

    def _mission_note(self, target: str, x: float, y: float, z: float) -> None:
        """Позиция аппарата миссии (сим-контур/фикстура) -> карта (сим-feed).

        Тот же канал, что POST /api/fleet/position.
        """
        self.fleet_report(target, x, y, z)

    def _mission_position_of(self, target: str):
        """Текущая позиция аппарата на карте (стартовая точка сим-аппарата)."""
        self._fleet_feed()  # свежие позиции (как перед снимком карты)
        for vehicle in self.fleet.snapshot()["vehicles"]:
            if vehicle["name"] == target and vehicle["x"] is not None:
                return vehicle["x"], vehicle["y"], vehicle["z"]
        return None

    def _fleet_note(self, handle: _MonitorHandle) -> None:
        """Адаптер телеметрии -> карта: LOCAL_POSITION_NED -> позиция аппарата.

        Один трек-такт на кадр (dedup по time_boot_ms) — трек повторяет эфир.
        Плохие значения с провода (NaN и т.п.) молча отбрасываются.
        """
        tel = handle.stats.telemetry.get("LOCAL_POSITION_NED")
        if not tel:
            return
        tb = tel.get("time_boot_ms")
        if tb is None or tb == handle.fleet_tb:
            return
        handle.fleet_tb = tb
        try:
            self.fleet.report(handle.target, tel["x"], tel["y"], tel["z"])
        except fleetmap.FleetMapError:
            pass

    # -- SysID и журнал событий (D4)

    def sysid_feed(self, sysid, source, name=None, data=None) -> None:
        """Наблюдение SysID извне (мост/сим-feed) — минимальный адаптер приёма."""
        try:
            self.sysids.sight(sysid, source, name=name, data=data)
        except sysid_mod.SysIdError as e:
            raise BackendError(str(e)) from e
        self._flush_model_events()

    def sysid_bind(self, sysid, name) -> None:
        """Привязать SysID к аппарату карты (для ролей); null — снять."""
        try:
            self.sysids.bind(sysid, name)
        except sysid_mod.SysIdError as e:
            raise BackendError(str(e)) from e
        self._flush_model_events()

    def sysid_state(self) -> dict:
        """Снимок реестра SysID: статус/источники/последние данные + роль из карты."""
        self._flush_model_events()
        snap = self.sysids.snapshot()
        roles = self.fleet.role_map()
        for entry in snap["sysids"]:
            entry["role"] = roles.get(entry["name"]) if entry["name"] else None
        return snap

    def events_state(self, after: int = 0) -> dict:
        """События журнала с seq > after (инкрементальное чтение, как у работ).

        Устаревший курсор (чужой запуск сервера) -> reset=True и журнал
        с начала одним ответом — клиент ресинхронизируется без петель.
        """
        self._flush_model_events()
        try:
            return self.events.snapshot(after)
        except eventlog.EventLogError as e:
            raise BackendError(str(e)) from e

    def _log_event(self, kind: str, message: str,
                   target: str | None = None) -> None:
        """Событие в журнале флота (ошибка формата не роняет операцию)."""
        try:
            self.events.add(kind, message, target)
        except eventlog.EventLogError:
            pass

    def _job_event(self, kind: str, target: str) -> None:
        """Запуск работы оператором -> событие журнала."""
        self._log_event("command", f"работа запущена: {kind} ({target})", target)

    def _flush_model_events(self) -> None:
        """Изменения карты/реестра -> журнал (роли, связь, полученные статусы)."""
        for change in self.fleet.drain_changes():
            name, old, new = change["name"], change["from"], change["to"]
            if change["kind"] == "role":
                self._log_event("role",
                                f"роль {name}: {old or 'нет данных'} → {new or 'нет данных'}",
                                name)
            elif old is None:
                if new == "alive":
                    self._log_event("status", f"получен статус: {name} — alive", name)
                else:
                    # заведён явным действием (роль) без данных — не «получен»
                    self._log_event("status",
                                    f"заведён на карте: {name} (нет данных)", name)
            elif new == "no_data":
                self._log_event("link", f"потеря связи: {name} (нет данных)", name)
            else:
                self._log_event("link", f"восстановление связи: {name}", name)
        for change in self.sysids.drain_changes():
            self._log_event(
                "status",
                f"новый SysID {change['sysid']} (источник: {change['source']})",
                f"SysID {change['sysid']}")
        for change in self.missions.drain_changes():
            self._log_event("mission", change["message"], change["target"])

    def _sysid_note(self, handle: _MonitorHandle, data: bytes) -> None:
        """Адаптер телеметрии -> реестр SysID: MAVLink-кадры -> наблюдения.

        Источник наблюдения — узел монитора; привязка SysID к аппарату —
        явная (bind), принадлежность не выдумываем. Probe-кадры link-test —
        не телеметрия.
        """
        for frame in handle.sysid_parser.feed(data):
            if mavframes.match_probe(frame) is not None:
                continue
            tel = mavframes.decode_telemetry(frame)
            payload = {tel["name"]: tel["values"]} if tel is not None else None
            with contextlib.suppress(sysid_mod.SysIdError):
                self.sysids.sight(frame.sysid, handle.target, data=payload)


# ---------------------------------------------------------------- реальный бэкенд


# USB-VID'ы наших ESP-узлов: CH343 и встроенный USB Espressif. Посторонние
# устройства (FC на STM32, пульт и т.п.) НЕ трогаем даже без реестра —
# esptool на их порты не гоняем.
FLEET_USB_VIDS = (0x1A86, 0x303A)


class RealBackend(Backend):
    """Реальные узлы: те же вызовы ядра, что делает CLI."""

    def __init__(self, esptool_binary: str | None = None,
                 release_root=None, nodes_file: str | None = None,
                 baud: int = 57600, now=None,
                 event_limit: int = eventlog.DEFAULT_LIMIT):
        super().__init__(now=now, event_limit=event_limit)
        self._esptool = Esptool(binary=esptool_binary)
        self._release_root = release_root
        self._nodes_file = nodes_file
        self.baud = baud
        self._cache: dict[str, dict] = {}
        self._cache_lock = threading.Lock()
        self._refreshed_at: float | None = None

    # -- узлы

    def _targets(self) -> list[tuple[str, str]]:
        registry = nodes_mod.load_registry(self._nodes_file)
        if registry:
            return [(n.name, n.port) for n in registry.values()]
        return [(p.device, p.device) for p in safeio.list_serial_ports()
                if p.device.startswith(("/dev/ttyACM", "/dev/ttyUSB"))
                and p.vid in FLEET_USB_VIDS]

    def _resolve(self, target: str) -> str:
        if not target:
            raise BackendError("не указан узел")
        try:
            return nodes_mod.resolve_node(target, nodes_mod.load_registry(self._nodes_file))
        except nodes_mod.NodeError as e:
            raise BackendError(str(e)) from e

    def status(self) -> dict:
        return {"tool": "fleet", "nodes_registered":
                len(self._targets()), "refreshed_at": self._refreshed_at}

    def list_nodes(self) -> list[dict]:
        with self._cache_lock:
            return [dict(s) for s in self._cache.values()]

    def start_refresh(self) -> Job:
        def work(job: Job) -> dict:
            targets = self._targets()
            if not targets:
                job.emit("нет узлов: реестр tools/fleet/nodes.csv пуст и serial-портов нет")
                return {"nodes": 0}
            job.emit(f"опрос узлов: {len(targets)}")
            found = {}
            for name, port in targets:
                job.emit(f"== {name} ({port}) ==")
                info = discover_mod.discover_port(port, esptool=self._esptool)
                summary = node_summary(name, port, info.chip, info.settings,
                                       info.http_info, info.errors)
                found[name] = summary
                for line in discover_mod.format_node(info).splitlines():
                    job.emit(line)
                # Наша прошивка (blimpnet): цепь сети — соседи из HELLO-таблицы,
                # включая узлы, доступные только по эфиру (FC, ESP бортов, база).
                chain = nodeconsole_mod.discover_chain(port)
                if chain["ok"]:
                    summary["node_id"] = chain["info"]["node_id"]
                    job.emit(f"  blimpnet 0x{chain['info']['node_id']:04X}, "
                             f"соседей в эфире: {len(chain['neighbors'])}")
                    for nb in chain["neighbors"]:
                        air_name = nodeconsole_mod.node_name(nb["node_id"])
                        if air_name not in found:
                            found[air_name] = air_summary(air_name, name, nb)
                            job.emit(f"  + {air_name}: эфир через {name} "
                                     f"(hops {nb['hops']})")
            # USB-узел и его копия «из эфира» — одно устройство: USB главнее.
            usb_ids = {s["node_id"] for s in found.values()
                       if s.get("link") == "usb" and s.get("node_id") is not None}
            for key in [k for k, s in found.items()
                        if s.get("link") == "espnow" and s.get("node_id") in usb_ids]:
                del found[key]
            with self._cache_lock:
                self._cache = found
                self._refreshed_at = time.time()
            return {"nodes": len(found)}

        return self.jobs.start("discover", "все узлы", work)

    def node_detail(self, target: str) -> dict:
        port = self._resolve(target)
        info = discover_mod.discover_port(port, esptool=self._esptool)
        summary = node_summary(target, port, info.chip, info.settings,
                               info.http_info, info.errors)
        settings = dict(info.settings or {})
        settings = {k: ("" if k in SECRET_KEYS else v) for k, v in settings.items()}
        summary.update({"settings": settings, "extra_keys": dict(info.extra_keys),
                        "secrets_hidden": list(SECRET_KEYS)})
        return summary

    def _cached_port(self, name: str) -> str | None:
        """Порт узла из кэша опроса (маршрутизация команд)."""
        with self._cache_lock:
            return (self._cache.get(name) or {}).get("port")

    def node_command(self, target: str, command: str) -> list[str]:
        """Команда консоли узла blimpnet: напрямую (USB) или через шлюз (эфир)."""
        command = command.strip()
        if not command:
            raise BackendError("пустая команда")
        with self._cache_lock:
            summary = dict(self._cache.get(target) or {})
        cache_miss = not summary
        if cache_miss:
            if target.startswith(("/dev/", "rfc2217://", "socket://", "tcp://")):
                summary = {"port": target}  # прямой порт — без предварительного опроса
            else:
                raise BackendError(
                    f"узел {target!r} не найден — нажмите «Обновить» (опрос узлов)")
        if not cache_miss and summary.get("node_id") is None:
            raise BackendError(
                f"узел {target!r} не на прошивке blimpnet — команда недоступна")
        try:
            if summary.get("port"):
                # свой USB: напрямую в свою консоль
                lines = nodeconsole_mod.console_command(summary["port"], command)
            else:
                # по эфиру: через консоль соседа-шлюза (ask <id> <команда>)
                via_port = self._cached_port(summary.get("via"))
                if not via_port:
                    raise BackendError(
                        f"шлюз {summary.get('via')!r} недоступен")
                lines = nodeconsole_mod.ask_node(via_port, summary["node_id"],
                                                 command)
        except BackendError:
            raise
        except Exception as e:  # noqa: BLE001
            raise BackendError(str(e)) from e
        if lines and lines[-1].startswith("нет ответа"):
            raise BackendError(lines[-1])
        self._log_event("command", f"команда узлу {target}: {command}", target)
        return lines

    # -- операции

    def start_flash(self, target: str, opts: dict) -> Job:
        port = self._resolve(target)

        def work(job: Job) -> dict:
            job.emit(f"прошивка {target} ({port})")
            result = flasher.flash_node(
                port, fw=opts.get("fw") or "dronebridge",
                variant=opts.get("variant") or None, esptool=self._esptool,
                release_root=self._release_root,
                erase=not opts.get("no_erase"), on_log=job.emit)
            out = {"ok": result.ok}
            if result.ok and opts.get("provision"):
                try:
                    settings = build_settings({}, None)
                except BackendError as e:
                    job.emit(f"provision: {e}")
                    out["provision"] = False
                    return out
                prov = provision_mod.provision_nvs(port, settings,
                                                   esptool=self._esptool,
                                                   on_log=job.emit)
                job.emit(f"provision: {'ok' if prov.ok else 'FAIL'}")
                out["provision"] = prov.ok
            return out

        return self.jobs.start("flash", target, work)

    def start_provision(self, target: str, settings: dict, opts: dict) -> Job:
        port = self._resolve(target)

        def work(job: Job) -> dict:
            job.emit(f"provision {target} ({port}) via "
                     f"{opts.get('via', 'nvs')}")
            shown = db_params.redact(settings)
            for key in db_params.PARAM_SPECS:
                if key in shown:
                    job.emit(f"  {key:15} = {shown[key]}")
            if opts.get("via") == "http":
                result = provision_mod.provision_http(port, settings,
                                                      on_log=job.emit)
            else:
                result = provision_mod.provision_nvs(
                    port, settings, esptool=self._esptool,
                    verify=not opts.get("no_verify"), on_log=job.emit)
            job.emit(f"итог: {'ok' if result.ok else 'FAIL'}"
                     + (" (проверено чтением)" if result.verified else ""))
            return {"ok": result.ok, "verified": result.verified,
                    "method": result.method}

        return self.jobs.start("provision", target, work)

    def start_link_test(self, a: str, b: str, opts: dict) -> Job:
        port_a = self._resolve(a) if a else None
        port_b = self._resolve(b) if b else None
        if not port_a or not port_b:
            raise BackendError("нужны оба узла: A и B")

        def work(job: Job) -> dict:
            job.emit(f"A = {port_a}, B = {port_b}")
            ser_a = safeio.open_checked(port_a, baud=self.baud)
            try:
                ser_b = safeio.open_checked(port_b, baud=self.baud)
            except Exception:
                ser_a.close()
                raise
            try:
                report = linktest.run_link_test(
                    ser_a, ser_b,
                    frames=int(opts.get("frames", 50)),
                    gap_s=float(opts.get("gap_ms", 20.0)) / 1000.0,
                    drain_s=float(opts.get("drain", 1.0)),
                    min_delivery=float(opts.get("min_delivery", 90.0)) / 100.0,
                    max_latency_ms=float(opts.get("max_latency", 1000.0)))
            finally:
                ser_a.close()
                ser_b.close()
            for line in report.format().splitlines():
                job.emit(line)
            return report_to_dict(report)

        return self.jobs.start("link-test", f"{port_a} <-> {port_b}", work)

    def run_command(self, argv: list[str]) -> tuple[int, str]:
        """Выполнить безопасную команду CLI тем же кодом (cli.main), вернуть вывод.

        Разрешены только команды без долгих блокирующих циклов: discover,
        doctor, cmd. Flash/provision/link-test идут через работы (кнопки UI).
        """
        import cli  # лениво: cli сам импортирует веб-слой в cmd_web
        if not argv or argv[0] not in ("discover", "doctor", "cmd"):
            raise BackendError(f"команда {argv[0] if argv else '?'} не разрешена "
                               "(консоль: discover, doctor, cmd)")
        out = io.StringIO()
        try:
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
                rc = cli.main(argv)
        except SystemExit as e:  # argparse ошибки аргументов
            raise BackendError(out.getvalue().strip() or f"выход: {e}") from e
        self._log_event("command", f"консоль: {' '.join(argv)}")
        return rc, out.getvalue()

    # -- монитор

    def _monitor_open(self, handle: _MonitorHandle) -> None:
        port = self._resolve(handle.target)
        handle.ser = safeio.open_checked(port, baud=self.baud)

    def _monitor_loop(self, handle: _MonitorHandle) -> None:
        try:
            while not handle.stop.is_set():
                data = handle.ser.read(256)
                if data:
                    handle.stats.feed(data)
                    self._fleet_note(handle)
                    self._sysid_note(handle, data)
        except Exception as e:  # noqa: BLE001 — ошибка в состоянии монитора
            handle.error = str(e)

    def _monitor_close(self, handle: _MonitorHandle) -> None:
        if handle.ser is not None:
            try:
                handle.ser.close()
            except Exception:  # noqa: BLE001
                pass


# ---------------------------------------------------------------- тестовая фикстура


def _fake_secret() -> str:
    return "D" + "emo0" * 10 + "yz"  # 43 символа Base64URL (формат прошивки)


class FakeBackend(Backend):
    """Тестовая фикстура без железа: синтетические узлы и трафик.

    Используется ТОЛЬКО тестами веб-слоя (интерфейс и ядро без железа).
    Трафик монитора — настоящие MAVLink/CRSF-кадры (mavframes/crsf), так что
    фикстура проверяет и парсеры ядра; прошивка/провижининг/эфирный тест
    симулируются с реалистичным логом и задержками (step_delay).
    """

    #: синтетические узлы: имя -> (порт, режим, proto, baud)
    FAKE_NODES = {
        "gnd":  ("/dev/ttyACM0", 5, 4, 57600),    # espnow_gnd, mavlink
        "air1": ("/dev/ttyACM1", 4, 4, 57600),    # espnow_air
        "air2": ("/dev/ttyACM2", 4, 4, 115200),
    }

    #: синтетические траектории аппаратов на карте: t (с) -> (x, y, z) метры
    _FLEET_MOTION = {
        "air1": lambda t: (5.0 + 4.0 * math.cos(t / 6.0),
                           5.0 + 4.0 * math.sin(t / 6.0),
                           -2.0 - 0.5 * math.sin(t / 11.0)),
        "air2": lambda t: (3.0 + 6.0 * math.sin(t / 9.0),
                           9.0 + 3.0 * math.cos(t / 13.0),
                           -1.5 - 0.3 * math.cos(t / 7.0)),
    }

    def __init__(self, step_delay: float = 0.25, now=None,
                 event_limit: int = eventlog.DEFAULT_LIMIT,
                 mission_transport: mission_mod.MissionTransport | None = None):
        # Миссии — через транспорт (D3): по умолчанию кинематическая фикстура
        # (SimMissionTransport); e2e «в симе» подключает настоящий сим-контур
        # (web/simrunner.SimProcessTransport -> mission_host). Позиции аппарата
        # миссии уходят в карту, стартовая точка — текущая позиция на карте.
        if mission_transport is None:
            mission_transport = mission_mod.SimMissionTransport()
        super().__init__(now=now, event_limit=event_limit,
                         mission_transport=mission_transport)
        if hasattr(mission_transport, "on_position"):
            mission_transport.on_position = self._mission_note
        if hasattr(mission_transport, "position_of"):
            mission_transport.position_of = self._mission_position_of
        self.step_delay = step_delay
        self._started = time.time()
        self._fleet_t0 = time.monotonic()

    # -- узлы

    def _fake_settings(self, name: str) -> dict:
        _port, mode, proto, baud = self.FAKE_NODES[name]
        settings = db_params.fleet_defaults(_fake_secret())
        settings.update({"esp32_mode": mode, "proto": proto, "baud": baud,
                         "wifi_hostname": f"db-{name}"})
        return settings

    def _fake_chip(self, name: str) -> ChipInfo:
        idx = list(self.FAKE_NODES).index(name) + 1
        return ChipInfo(chip="esp32s3", chip_pretty="ESP32-S3",
                        chip_id=f"0x0{idx:07x}",
                        mac=f"aa:bb:cc:dd:ee:{idx:02x}")

    def _fake_http_info(self, name: str = "") -> dict:
        return {"major_version": 2, "minor_version": 4, "patch_version": 1,
                "db_build_version": 23, "esp_chip_model": "ESP32-S3",
                "esp_mac": self._fake_chip(name).mac if name else ""}

    def _fake_summary(self, name: str) -> dict:
        port, _mode, _proto, _baud = self.FAKE_NODES[name]
        return node_summary(name, port, self._fake_chip(name),
                            self._fake_settings(name),
                            self._fake_http_info(name), [])

    def status(self) -> dict:
        return {"tool": "fleet", "nodes_registered":
                len(self.FAKE_NODES), "refreshed_at": self._refreshed_at}

    def list_nodes(self) -> list[dict]:
        if self._refreshed_at is None:
            # фикстура: список всегда «свежий»
            self._refreshed_at = time.time()
        return [self._fake_summary(name) for name in self.FAKE_NODES]

    def start_refresh(self) -> Job:
        def work(job: Job) -> dict:
            job.emit("фикстура: синтетические узлы (без железа)")
            for name in self.FAKE_NODES:
                summary = self._fake_summary(name)
                job.emit(f"== {name} ({summary['port']}) ==")
                job.emit(f"  чип:    {summary['chip']}  chip-id: {summary['chip_id']}"
                         f"  MAC: {summary['mac']}")
                job.emit(f"  http:   прошивка {summary['firmware']}")
                self._sleep()
            self._refreshed_at = time.time()
            return {"nodes": len(self.FAKE_NODES)}

        return self.jobs.start("discover", "все узлы", work)

    def _need_node(self, target: str) -> str:
        name = target or ""
        if name in self.FAKE_NODES:
            return name
        if nodes_mod.looks_like_port(name):
            for n, (p, *_rest) in self.FAKE_NODES.items():
                if p == name:
                    return n
        raise BackendError(f"нет тестового узла {target!r}; есть: "
                           f"{', '.join(self.FAKE_NODES)}")

    def node_detail(self, target: str) -> dict:
        name = self._need_node(target)
        settings = self._fake_settings(name)
        out = self._fake_summary(name)
        out.update({
            "settings": {k: ("" if k in SECRET_KEYS else v)
                         for k, v in settings.items()},
            "extra_keys": {"bind_role": "0"},
            "secrets_hidden": list(SECRET_KEYS),
        })
        return out

    def node_command(self, target: str, command: str) -> list[str]:
        name = self._need_node(target)
        self._log_event("command", f"команда узлу {name}: {command}", name)
        return [f"[тест] {name}: {command}", "ok"]

    # -- операции

    def _sleep(self) -> None:
        if self.step_delay:
            time.sleep(self.step_delay)

    def start_flash(self, target: str, opts: dict) -> Job:
        name = self._need_node(target)

        def work(job: Job) -> dict:
            job.emit("[тест] железо недоступно — симуляция прошивки")
            summary = self._fake_summary(name)
            for line in [f"чип: {summary['chip']}, вариант: esp32s3",
                         "  0x000000  bootloader.bin",
                         "  0x008000  partition-table.bin",
                         "  0x010000  db_esp32.bin",
                         "  0x190000  www.bin"]:
                job.emit(line)
                self._sleep()
            job.emit("erase-flash: ok")
            self._sleep()
            job.emit("write-flash: ok")
            out = {"ok": True}
            if opts.get("provision"):
                for line in ["nvs-образ: 24576 байт, 27 параметров",
                             "write-flash nvs: ok",
                             "verify: ok, прочитано 27 ключей"]:
                    job.emit(line)
                    self._sleep()
                job.emit("provision: ok")
                out["provision"] = True
            return out

        return self.jobs.start("flash", target, work)

    def start_provision(self, target: str, settings: dict, opts: dict) -> Job:
        name = self._need_node(target)

        def work(job: Job) -> dict:
            job.emit(f"[тест] provision {name} via {opts.get('via', 'nvs')}")
            shown = db_params.redact(settings)
            for key in db_params.PARAM_SPECS:
                if key in shown:
                    job.emit(f"  {key:15} = {shown[key]}")
                    self._sleep()
            for line in ["nvs-образ: 24576 байт, 27 параметров",
                         "write-flash nvs: ok",
                         "verify: ok, прочитано 27 ключей"]:
                job.emit(line)
                self._sleep()
            job.emit("итог: ok (проверено чтением)")
            return {"ok": True, "verified": True, "method": "nvs"}

        return self.jobs.start("provision", target, work)

    def start_link_test(self, a: str, b: str, opts: dict) -> Job:
        if not a or not b:
            raise BackendError("нужны оба узла: A и B")
        name_a = self._need_node(a)
        name_b = self._need_node(b)

        def work(job: Job) -> dict:
            job.emit(f"[тест] A = {self.FAKE_NODES[name_a][0]}, "
                     f"B = {self.FAKE_NODES[name_b][0]}")
            frames = int(opts.get("frames", 50))
            self._sleep()
            # синтетические задержки 6..18 мс; потери ~10% (не больше 2)
            lost = min(2, frames // 10)
            rng_a2b = [6.0 + (i % 13) * 0.9 for i in range(frames - lost)]
            rng_b2a = [7.0 + (i % 11) * 1.1 for i in range(frames)]
            report = linktest.LinkReport(
                a2b=linktest.DirectionResult("A->B", sent=frames,
                                             received=len(rng_a2b),
                                             latencies_ms=rng_a2b),
                b2a=linktest.DirectionResult("B->A", sent=frames,
                                             received=len(rng_b2a),
                                             latencies_ms=rng_b2a),
                min_delivery=float(opts.get("min_delivery", 90.0)) / 100.0,
                max_latency_ms=float(opts.get("max_latency", 1000.0)))
            for line in report.format().splitlines():
                job.emit(line)
                self._sleep()
            return report_to_dict(report)

        return self.jobs.start("link-test", f"{name_a} <-> {name_b}", work)

    def run_command(self, argv: list[str]) -> tuple[int, str]:
        out = self._run_command(argv)
        self._log_event("command", f"консоль: {' '.join(argv)}")
        return out

    def _run_command(self, argv: list[str]) -> tuple[int, str]:
        if not argv:
            raise BackendError("пустая команда")
        cmd = argv[0]
        if cmd == "help":
            return 0, ("тест-консоль: discover [узел|--all], doctor,\n"
                       "  cmd <узел> raw <hex|текст> [--hex]\n"
                       "(данные синтетические)")
        if cmd == "doctor":
            report = doctor_mod.DoctorReport()
            report.usbipd_error = "фикстура: usbipd.exe недоступен"
            for i, name in enumerate(self.FAKE_NODES, 1):
                port, *_ = self.FAKE_NODES[name]
                report.ports.append(safeio.PortInfo(
                    device=port, vid=0x1A86, pid=0x55D4,
                    description=f"USB Serial (тест {name})"))
                report.probes[port] = safeio.PortProbe(port, alive=True,
                                                       detail="открывается")
            report.recommendations.append("фикстура: данные синтетические")
            return 0, doctor_mod.format_report(report)
        if cmd == "discover":
            names = [a for a in argv[1:] if not a.startswith("-")] \
                or list(self.FAKE_NODES)
            blocks = []
            for name in names:
                name = self._need_node(name)
                s = self._fake_summary(name)
                info = discover_mod.NodeInfo(
                    port=s["port"], chip=self._fake_chip(name),
                    settings=self._fake_settings(name),
                    http_info=self._fake_http_info(name))
                blocks.append(discover_mod.format_node(info))
            return 0, "\n\n".join(blocks) + "\n"
        if cmd == "cmd":
            # cmd <узел> raw <данные> [--hex] [--wait S]
            if len(argv) < 4 or argv[2] != "raw":
                raise BackendError("тест-консоль cmd: ожидается cmd <узел> raw <данные>")
            name = self._need_node(argv[1])
            data = rawcmd.parse_data(argv[3], as_hex="--hex" in argv[4:])
            # «ответ узла» — валидный MAVLink HEARTBEAT (проверяет и парсер)
            payload = struct.pack("<IBBBBB", 0x30000, 1, 3, 0x80, 4, 3)
            response = mavframes.build_frame_v2(0, payload, seq=7, sysid=42)
            out = (f"[тест] {name}: отправлено {len(data)} байт, "
                   f"получено {len(response)} байт\n"
                   + rawcmd.hexdump(response))
            return 0 if response else 1, out
        raise BackendError(f"тест-консоль: неизвестная команда {cmd!r} (help — список)")

    # -- монитор (синтетический MAVLink/CRSF трафик через настоящие парсеры)

    def _monitor_open(self, handle: _MonitorHandle) -> None:
        self._need_node(handle.target)

    def _monitor_loop(self, handle: _MonitorHandle) -> None:
        t0 = time.monotonic()
        seq = 0
        try:
            while not handle.stop.is_set():
                t = time.monotonic() - t0
                seq += 1
                chunk = b"".join([
                    mavframes.build_frame_v2(
                        0, struct.pack("<IBBBBB", int(t * 1000) & 0xFFFFFFFF,
                                       1, 3, 0x80, 4, 3), seq=seq & 0xFF, sysid=42),
                    mavframes.build_frame_v2(
                        32, struct.pack("<Iffffff", int(t * 1000) & 0xFFFFFFFF,
                                        10.0 * math.sin(t / 5), 8.0 * math.cos(t / 7),
                                        -2.5, 0.4 * math.sin(t / 3),
                                        0.3 * math.cos(t / 4), -0.05),
                        seq=seq & 0xFF, sysid=42),
                    mavframes.build_frame_v2(
                        30, struct.pack("<Iffffff", int(t * 1000) & 0xFFFFFFFF,
                                        0.02 * math.sin(t / 2), 0.01, 0.5 + t / 40,
                                        0.0, 0.0, 0.01),
                        seq=seq & 0xFF, sysid=42),
                    # второй борт в эфире (SysID 7): агрегация по источникам (D4)
                    mavframes.build_frame_v2(
                        0, struct.pack("<IBBBBB", int(t * 1000) & 0xFFFFFFFF,
                                       2, 12, 0x00, 4, 3), seq=seq & 0xFF, sysid=7),
                    mavframes.build_frame_v2(
                        74, struct.pack("<ffffhH", 0.5 * abs(math.sin(t / 8)),
                                        0.4, 1.2, 0.0, 90, 30),
                        seq=seq & 0xFF, sysid=7),
                    self._fake_crsf_link(t),
                    self._fake_crsf_rc(seq),
                ])
                handle.stats.feed(chunk)
                self._fleet_note(handle)
                self._sysid_note(handle, chunk)
                handle.stop.wait(0.2)
        except Exception as e:  # noqa: BLE001 — ошибка в состоянии монитора
            handle.error = str(e)

    @staticmethod
    def _fake_crsf_link(t: float) -> bytes:
        lq = int(92 + 6 * math.sin(t / 9))
        payload = bytes([80, 82, lq, 0xF6, int(t) % 2, 2, 3, 70, lq - 2, 8])
        body = bytes([crsf.FRAME_LINK_STATISTICS]) + payload
        return bytes([0xC8, len(body) + 1]) + body + bytes([crsf.crc8(body)])

    @staticmethod
    def _fake_crsf_rc(seq: int) -> bytes:
        payload = struct.pack("<HHHHHHHHHHHHHHHH", *([992 + (seq % 3)] * 16))
        body = bytes([crsf.FRAME_RC_CHANNELS]) + payload
        return bytes([0xC8, len(body) + 1]) + body + bytes([crsf.crc8(body)])

    def _monitor_close(self, handle: _MonitorHandle) -> None:
        pass

    # -- карта флота (синтетическая динамика — «живая карта» без железа)

    def _fleet_feed(self) -> None:
        """Траектории air1/air2 по текущему времени — растущие треки без железа."""
        t = time.monotonic() - self._fleet_t0
        for name, motion in self._FLEET_MOTION.items():
            if self.missions.owns(name):
                continue  # позицией владеет аппарат миссии (D3)
            x, y, z = motion(t)
            self.fleet.report(name, x, y, z)
