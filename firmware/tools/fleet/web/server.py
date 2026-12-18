"""HTTP-сервер веб-интерфейса fleet (только stdlib: http.server).

JSON API (тела запросов/ответов — JSON; ошибки: {"ok": false, "error": ...}):

  GET  /api/status             — состояние (число узлов);
  GET  /api/nodes              — узлы (кэш discover): чип/MAC/прошивка/режим;
  POST /api/nodes/refresh      — обновить список узлов (работа kind=discover);
  GET  /api/params             — NVS-параметры для формы (группы, enum, диапазоны);
  GET  /api/node?target=NAME   — узел: настройки NVS (секреты скрыты);
  POST /api/jobs               — запустить работу: flash | provision | link-test;
  GET  /api/jobs/ID?after=N    — состояние работы + новые строки лога (стрим);
  POST /api/monitor/start      — {target} начать съём трафика;
  POST /api/monitor/stop       — остановить монитор;
  GET  /api/monitor/state      — снимок: счётчики MAVLink/CRSF, LQ, телеметрия;
  POST /api/console/run        — {argv: "discover gnd"} выполнить команду fleet.

Карта флота (D2; координаты — метры, LOCAL_POSITION_NED: x/y — плоскость зала):

  GET  /api/fleet              — карта: якоря UWB, треки, статусы/роли аппаратов;
  POST /api/fleet/config       — {hall?, anchors?, track_limit?} настройки карты;
  POST /api/fleet/role         — {target, role: ACTIVE|STANDBY|null} роль аппарата;
  POST /api/fleet/position     — {target, x, y, z} позиция извне (мост/сим-feed).

SysID и журнал событий (D4; роли — через /api/fleet/role, не дублируются):

  GET  /api/sysids             — все SysID сети: роль/статус/источники/данные;
  POST /api/sysids/feed        — {sysid, source, name?, data?} наблюдение извне;
  POST /api/sysids/bind        — {sysid, name|null} привязка SysID к аппарату;
  GET  /api/events?after=N     — журнал событий флота (инкрементально, с seq;
                                 устаревший курсор чужого запуска -> reset=true
                                 и журнал с начала одним ответом).

Миссии (D3; транспорт — web/mission.py, точка расширения под MAVLink MISSION):

  GET  /api/mission              — миссии: точки, состояние, текущая точка;
  POST /api/mission/points       — {target, points} список точек (замена:
                                   порядок/правки/удаление/очистка);
  POST /api/mission/upload       — {target} заливка точек аппарату;
  POST /api/mission/start        — {target} начать выполнение;
  POST /api/mission/cancel       — {target} отменить выполнение.

Фронтенд — один файл static/index.html (HTML+CSS+JS без сборщика).
"""

from __future__ import annotations

import json
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from web.backend import (Backend, BackendError, build_settings,
                         param_specs, validate_settings)

STATIC_DIR = Path(__file__).resolve().parent / "static"
MAX_BODY = 256 * 1024


class FleetWebServer(ThreadingHTTPServer):
    """ThreadingHTTPServer с бэкендом fleet (daemon-потоки запросов)."""

    daemon_threads = True

    def __init__(self, addr, backend: Backend):
        super().__init__(addr, FleetHandler)
        self.backend = backend


class FleetHandler(BaseHTTPRequestHandler):
    """Маршрутизация /api/* и отдача статики."""

    server_version = "fleet-web/1.0"

    # -- ответы

    def _send(self, code: int, body: bytes, content_type: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj: dict, code: int = 200) -> None:
        self._send(code, json.dumps(obj).encode(), "application/json; charset=utf-8")

    def _ok(self, **fields) -> None:
        self._json({"ok": True, **fields})

    def _error(self, code: int, message: str) -> None:
        self._json({"ok": False, "error": message}, code)

    def _body(self) -> dict:
        length = int(self.headers.get("Content-Length") or 0)
        if length > MAX_BODY:
            raise BackendError("тело запроса слишком большое")
        raw = self.rfile.read(length) if length else b""
        if not raw:
            return {}
        try:
            data = json.loads(raw)
        except json.JSONDecodeError as e:
            raise BackendError(f"не JSON в теле запроса: {e}") from e
        if not isinstance(data, dict):
            raise BackendError("тело запроса — ожидается JSON-объект")
        return data

    def _after(self, query: dict) -> int:
        """Параметр after=N (курсор инкрементального чтения) -> int либо 400."""
        raw = query.get("after", "0") or "0"
        try:
            return int(raw)
        except ValueError as e:
            raise BackendError(
                f"after: ожидается целое число, получено {raw!r}") from e

    # -- маршруты

    def do_GET(self) -> None:  # noqa: N802 — API http.server
        parsed = urllib.parse.urlparse(self.path)
        route = parsed.path
        query = {k: v[0] for k, v in urllib.parse.parse_qs(parsed.query).items()}
        try:
            if route in ("/", "/index.html"):
                return self._static("index.html")
            if route.startswith("/static/"):
                return self._static(route[len("/static/"):])
            if route == "/api/status":
                return self._ok(**self.server.backend.status())
            if route == "/api/nodes":
                return self._ok(nodes=self.server.backend.list_nodes())
            if route == "/api/params":
                return self._ok(params=param_specs())
            if route == "/api/node":
                return self._ok(node=self.server.backend.node_detail(
                    query.get("target", "")))
            if route.startswith("/api/jobs/"):
                job_id = route[len("/api/jobs/"):]
                return self._ok(**self.server.backend.jobs.get(job_id)
                                .snapshot(self._after(query)))
            if route == "/api/monitor/state":
                return self._ok(**self.server.backend.monitor_state())
            if route == "/api/fleet":
                return self._ok(**self.server.backend.fleet_state())
            if route == "/api/sysids":
                return self._ok(**self.server.backend.sysid_state())
            if route == "/api/events":
                return self._ok(**self.server.backend.events_state(
                    self._after(query)))
            if route == "/api/mission":
                return self._ok(missions=self.server.backend.mission_state())
            return self._error(404, f"нет маршрута GET {route}")
        except BackendError as e:
            return self._error(400, str(e))
        except Exception as e:  # noqa: BLE001 — не ронять поток сервера
            return self._error(500, f"внутренняя ошибка: {e}")

    def do_POST(self) -> None:  # noqa: N802 — API http.server
        parsed = urllib.parse.urlparse(self.path)
        route = parsed.path
        try:
            body = self._body()
            backend = self.server.backend
            if route == "/api/nodes/refresh":
                job = backend.start_refresh()
                return self._ok(job=job.id)
            if route == "/api/jobs":
                return self._ok(job=self._start_job(backend, body).id)
            if route == "/api/monitor/start":
                backend.monitor_start(str(body.get("target", "")))
                return self._ok()
            if route == "/api/monitor/stop":
                backend.monitor_stop()
                return self._ok()
            if route == "/api/nodecmd":
                lines = backend.node_command(str(body.get("target", "")),
                                             str(body.get("command", "")))
                return self._ok(lines=lines)
            if route == "/api/fleet/config":
                backend.fleet_configure(body)
                return self._ok(**backend.fleet_state())
            if route == "/api/fleet/role":
                backend.fleet_role(str(body.get("target", "")),
                                   body.get("role"))
                return self._ok(**backend.fleet_state())
            if route == "/api/fleet/position":
                backend.fleet_report(str(body.get("target", "")),
                                     body.get("x"), body.get("y"),
                                     body.get("z", 0.0))
                return self._ok(**backend.fleet_state())
            if route == "/api/sysids/feed":
                backend.sysid_feed(body.get("sysid"), body.get("source"),
                                   name=body.get("name"),
                                   data=body.get("data"))
                return self._ok(**backend.sysid_state())
            if route == "/api/sysids/bind":
                backend.sysid_bind(body.get("sysid"), body.get("name"))
                return self._ok(**backend.sysid_state())
            if route == "/api/mission/points":
                # target — как есть: валидирует модель миссий (непустая
                # строка), JSON-объект/список не превращается в «имя»
                return self._ok(mission=backend.mission_points(
                    body.get("target"), body.get("points")))
            if route == "/api/mission/upload":
                return self._ok(mission=backend.mission_upload(
                    body.get("target")))
            if route == "/api/mission/start":
                return self._ok(mission=backend.mission_start(
                    body.get("target")))
            if route == "/api/mission/cancel":
                return self._ok(mission=backend.mission_cancel(
                    body.get("target")))
            if route == "/api/console/run":
                argv = str(body.get("argv", "")).split()
                if not argv:
                    raise BackendError("пустая команда")
                rc, output = backend.run_command(argv)
                return self._ok(rc=rc, output=output)
            return self._error(404, f"нет маршрута POST {route}")
        except BackendError as e:
            return self._error(400, str(e))
        except Exception as e:  # noqa: BLE001
            return self._error(500, f"внутренняя ошибка: {e}")

    def _start_job(self, backend: Backend, body: dict):
        kind = str(body.get("kind", ""))
        if kind == "flash":
            return backend.start_flash(str(body.get("target", "")), body)
        if kind == "provision":
            overrides = body.get("settings") or {}
            if not isinstance(overrides, dict):
                raise BackendError("settings: ожидается объект key->value")
            settings = build_settings(validate_settings(overrides))
            return backend.start_provision(str(body.get("target", "")),
                                           settings, body)
        if kind == "link-test":
            return backend.start_link_test(str(body.get("a", "")),
                                           str(body.get("b", "")), body)
        raise BackendError(f"неизвестный вид работы {kind!r} "
                           "(flash | provision | link-test)")

    def _static(self, name: str) -> None:
        path = STATIC_DIR / Path(name).name  # без выхода из каталога статики
        if not path.is_file():
            return self._error(404, f"нет файла {name!r}")
        ctype = "text/html; charset=utf-8" if path.suffix == ".html" \
            else "text/javascript; charset=utf-8" if path.suffix == ".js" \
            else "text/css; charset=utf-8" if path.suffix == ".css" \
            else "application/octet-stream"
        self._send(200, path.read_bytes(), ctype)

    def log_message(self, fmt: str, *args) -> None:
        """Тихий лог (сервер щёлкает каждые ~0.3 с при поллинге)."""
        pass


def make_server(host: str, port: int, backend: Backend) -> FleetWebServer:
    """Создать сервер (для тестов: port=0 -> свободный порт)."""
    return FleetWebServer((host, port), backend)


def run_server(host: str, port: int, backend: Backend) -> int:
    """Запустить сервер до Ctrl+C."""
    server = make_server(host, port, backend)
    real_port = server.server_address[1]
    print(f"fleet web: http://{host}:{real_port}/  [реальные узлы]", flush=True)
    print("Ctrl+C — остановить", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nостановлено")
    finally:
        server.shutdown()
        server.server_close()
    return 0
