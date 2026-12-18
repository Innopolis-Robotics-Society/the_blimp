"""HTTP-сервер FC-конфигуратора (только stdlib: http.server).

JSON API (тела запросов/ответов — JSON; ошибки: {"ok": false, "error": ...}):

  GET  /api/status             — состояние: соединение, транспорт, пакеты/с;
  GET  /api/telemetry          — снапшот живых данных (все вкладки);
  GET  /api/log?after=N        — журнал событий (инкрементально);
  GET  /api/params             — кэш параметров FC;
  POST /api/connect            — {transport: "usb"|"blimpnet", port};
  POST /api/disconnect         — отключиться;
  POST /api/params/read        — опросить параметры (PARAM_REQUEST_LIST);
  POST /api/params/set         — {name, value} запись (PARAM_SET);
  POST /api/motors/test        — safety-gate: {enable, confirm, throttle};
  POST /api/cli                — {command} команда консоли FC.

Фронтенд — один файл static/index.html (HTML+CSS+JS без сборщика/CDN).
"""

from __future__ import annotations

import json
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from backend import BackendError, FcBackend

STATIC_DIR = Path(__file__).resolve().parent / "static"
MAX_BODY = 64 * 1024


class FcWebServer(ThreadingHTTPServer):
    """ThreadingHTTPServer с бэкендом FC (daemon-потоки запросов)."""

    daemon_threads = True

    def __init__(self, addr, backend: FcBackend):
        super().__init__(addr, FcWebHandler)
        self.backend = backend


class FcWebHandler(BaseHTTPRequestHandler):
    """Маршрутизация /api/* и отдача статики."""

    server_version = "fcweb/1.0"

    # -- ответы

    def _send(self, code: int, body: bytes, content_type: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj: dict, code: int = 200) -> None:
        self._send(code, json.dumps(obj).encode(),
                   "application/json; charset=utf-8")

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
        raw = query.get("after", "0") or "0"
        try:
            return int(raw)
        except ValueError as e:
            raise BackendError(
                f"after: ожидается целое число, получено {raw!r}") from e

    # -- маршруты

    def do_GET(self) -> None:  # noqa: N802 - API http.server
        parsed = urllib.parse.urlparse(self.path)
        route = parsed.path
        query = {k: v[0] for k, v in urllib.parse.parse_qs(parsed.query).items()}
        backend = self.server.backend
        try:
            if route in ("/", "/index.html"):
                return self._static("index.html")
            if route.startswith("/static/"):
                return self._static(route[len("/static/"):])
            if route == "/api/status":
                return self._ok(**backend.status())
            if route == "/api/telemetry":
                return self._ok(telemetry=backend.telemetry())
            if route == "/api/log":
                return self._ok(**backend.log(self._after(query)))
            if route == "/api/params":
                return self._ok(params=backend.params())
            return self._error(404, f"нет маршрута GET {route}")
        except BackendError as e:
            return self._error(400, str(e))
        except Exception as e:  # noqa: BLE001 - не ронять поток сервера
            return self._error(500, f"внутренняя ошибка: {e}")

    def do_POST(self) -> None:  # noqa: N802 - API http.server
        parsed = urllib.parse.urlparse(self.path)
        route = parsed.path
        backend = self.server.backend
        try:
            body = self._body()
            if route == "/api/connect":
                status = backend.connect(str(body.get("transport", "")),
                                         str(body.get("port", "")))
                return self._ok(**status)
            if route == "/api/disconnect":
                return self._ok(**backend.disconnect())
            if route == "/api/params/read":
                return self._ok(**backend.params_read())
            if route == "/api/params/set":
                return self._ok(**backend.params_set(
                    str(body.get("name", "")), body.get("value")))
            if route == "/api/motors/test":
                return self._ok(motor_test=backend.motor_test(body))
            if route == "/api/cli":
                return self._ok(**backend.cli(str(body.get("command", ""))))
            return self._error(404, f"нет маршрута POST {route}")
        except BackendError as e:
            return self._error(400, str(e))
        except Exception as e:  # noqa: BLE001
            return self._error(500, f"внутренняя ошибка: {e}")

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


def make_server(host: str, port: int, backend: FcBackend) -> FcWebServer:
    """Создать сервер (для тестов: port=0 -> свободный порт)."""
    return FcWebServer((host, port), backend)


def run_server(host: str, port: int, backend: FcBackend) -> int:
    """Запустить сервер до Ctrl+C."""
    server = make_server(host, port, backend)
    real_port = server.server_address[1]
    print(f"fcweb: http://{host}:{real_port}/  [FC конфигуратор]", flush=True)
    print("Ctrl+C — остановить", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nостановлено")
    finally:
        server.shutdown()
        server.server_close()
    return 0
