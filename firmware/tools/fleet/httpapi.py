"""HTTP API веб-морды DroneBridge for ESP32 v2.4.1 (клиент) + OTA-протокол.

Endpoints DroneBridge v2.4.1 (main/http_server.c, тег v2.4.1):
  GET  /api/system/info     — версия прошивки, модель чипа, MAC;
  GET  /api/system/clients  — подключённые Wi-Fi/UDP клиенты;
  GET  /api/system/stats    — статистика;
  GET  /api/settings        — все настройки JSON (ключ = имя NVS);
  POST /api/settings        — применить настройки (JSON), сохранить и перезагрузить
                              (ответ {"status": "success", "msg": "Settings changed! Rebooting ..."});
  POST /api/settings/espnow-secret/rotate — сгенерировать новый секрет ESP-NOW;
  POST /api/settings/clients/udp, DELETE /api/settings/clients/clear_udp.

Авторизации нет (как в прошивке). Работает, когда узел в Wi-Fi-режиме.

OTA-протокол НАШЕЙ будущей прошивки узлов (у DroneBridge этих endpoints нет):
  POST /api/system/reboot   — перезагрузка ({"status": "success"} -> esp_restart());
  POST /api/firmware        — OTA-загрузка app-образа (application/octet-stream,
                              Content-Length обязателен), esp_ota_begin/write/end,
                              ответ {"status": "success", "version": ...}, затем
                              перезагрузка. Возможность определяется по полю
      "capabilities": ["ota", "reboot"] в GET /api/system/info.
"""

from __future__ import annotations

import json
import urllib.error
import urllib.request
from pathlib import Path

DEFAULT_TIMEOUT = 5.0
DEFAULT_UPLOAD_TIMEOUT = 300.0
UPLOAD_CHUNK = 8192


class HttpApiError(Exception):
    """Узел недоступен / неожиданный ответ."""


def _request(url: str, data=None, timeout: float = DEFAULT_TIMEOUT,
             method: str = "GET", content_type: str = "application/json",
             content_length: int | None = None) -> dict:
    req = urllib.request.Request(url, data=data, method=method)
    if data is not None:
        req.add_header("Content-Type", content_type)
        if content_length is not None:
            req.add_header("Content-Length", str(content_length))
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            body = resp.read()
    except (urllib.error.URLError, OSError, ValueError) as e:
        raise HttpApiError(f"{url}: {e}") from e
    try:
        return json.loads(body)
    except json.JSONDecodeError as e:
        raise HttpApiError(f"{url}: не JSON в ответе: {body[:100]!r}") from e


def get_system_info(host: str, timeout: float = DEFAULT_TIMEOUT) -> dict:
    return _request(f"http://{host}/api/system/info", timeout=timeout)


def get_settings(host: str, timeout: float = DEFAULT_TIMEOUT) -> dict:
    return _request(f"http://{host}/api/settings", timeout=timeout)


def post_settings(host: str, settings: dict, timeout: float = DEFAULT_TIMEOUT) -> dict:
    """Применить настройки (узел сохранит их в NVS и перезагрузится)."""
    body = json.dumps(settings).encode()
    return _request(f"http://{host}/api/settings", data=body, timeout=timeout,
                    method="POST")


def post_reboot(host: str, timeout: float = DEFAULT_TIMEOUT) -> dict:
    """Перезагрузка узла (endpoint нашей прошивки; у DroneBridge его нет)."""
    return _request(f"http://{host}/api/system/reboot", data=b"", timeout=timeout,
                    method="POST")


class _CountingReader:
    """Файловый объект с колбэком прогресса (on_progress(отправлено, всего))."""

    def __init__(self, f, total: int, on_progress=None):
        self._f = f
        self._total = total
        self._sent = 0
        self._on_progress = on_progress

    def read(self, size: int = -1) -> bytes:
        chunk = self._f.read(size)
        if not chunk:
            return chunk
        self._sent += len(chunk)
        if self._on_progress is not None:
            self._on_progress(self._sent, self._total)
        return chunk


def post_firmware(host: str, image_path: str | Path,
                  timeout: float = DEFAULT_UPLOAD_TIMEOUT,
                  on_progress=None) -> dict:
    """OTA-загрузка app-образа узлу: POST /api/firmware (сырые байты).

    on_progress(отправлено_байт, всего_байт) зовётся по мере отправки.
    Endpoint есть только у нашей прошивки (capabilities: ["ota"]).
    """
    image_path = Path(image_path)
    size = image_path.stat().st_size
    with image_path.open("rb") as f:
        data = _CountingReader(f, size, on_progress)
        return _request(f"http://{host}/api/firmware", data=data,
                        timeout=timeout, method="POST",
                        content_type="application/octet-stream",
                        content_length=size)
