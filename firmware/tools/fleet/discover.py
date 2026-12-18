"""fleet discover — опрос узлов: чип/MAC, настройки из NVS, HTTP-информация.

Источники данных (по убыванию надёжности):
  1. esptool chip-id / read-mac — тип чипа, Chip ID, MAC (порт USB-UART);
  2. чтение раздела nvs (0x9000, 0x6000) + парсинг образа (nvs_image) —
     все текущие настройки: режим, протокол, baud, ssid и т.д.;
  3. HTTP /api/system/info и /api/settings — когда узел в Wi-Fi-режиме
     и указан --http или известен его IP.
"""

from __future__ import annotations

import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import db_params
import esptool_client
import httpapi
import nvs_image
from esptool_client import ChipInfo, Esptool, EsptoolError, NVS_PARTITION_OFFSET, NVS_PARTITION_SIZE


@dataclass
class NodeInfo:
    """Всё, что удалось узнать об узле."""
    port: str
    chip: ChipInfo | None = None
    settings: dict | None = None          # известные ключи (значения приведены к типам)
    extra_keys: dict = field(default_factory=dict)  # ключи вне таблицы (напр. bind_role)
    http_info: dict | None = None
    http_settings: dict | None = None
    errors: list[str] = field(default_factory=list)


def _items_to_settings(items: list[nvs_image.NvsItem]) -> tuple[dict, dict]:
    settings: dict = {}
    extra: dict = {}
    for it in items:
        if it.key in db_params.PARAM_SPECS:
            try:
                settings[it.key] = db_params.validate(it.key, it.value)
            except db_params.ParamError:
                settings[it.key] = it.value  # вне диапазона — показываем как есть
        else:
            extra[it.key] = it.value
    return settings, extra


def discover_port(port: str, esptool: Esptool | None = None,
                  use_http: bool = False,
                  http_host: str | None = None) -> NodeInfo:
    """Опрос одного узла. Не бросает исключений — ошибки в info.errors."""
    info = NodeInfo(port=port)
    esptool = esptool or Esptool()

    # 1. идентификация чипа
    try:
        info.chip = esptool.identify(port)
    except EsptoolError as e:
        info.errors.append(f"chip-id: {e}")
        return info

    # 2. дамп NVS-раздела с настройками
    try:
        with tempfile.TemporaryDirectory() as td:
            dump_path = Path(td) / "nvs.bin"
            result = esptool.read_flash(port, NVS_PARTITION_OFFSET, NVS_PARTITION_SIZE, dump_path)
            if not result.ok:
                raise EsptoolError(result.output.strip()[-300:])
            items = nvs_image.parse_image(dump_path.read_bytes())
            info.settings, info.extra_keys = _items_to_settings(items)
    except (EsptoolError, nvs_image.NvsError, OSError) as e:
        info.errors.append(f"nvs: {e}")

    # 3. HTTP (если просят)
    host = http_host or "192.168.2.1"
    if use_http:
        try:
            info.http_info = httpapi.get_system_info(host, timeout=3.0)
        except httpapi.HttpApiError as e:
            info.errors.append(f"http: {e}")
        try:
            info.http_settings = httpapi.get_settings(host, timeout=3.0)
        except httpapi.HttpApiError:
            pass
    return info


def _display_value(key: str, value: object) -> str:
    if key == "esp32_mode" and isinstance(value, int):
        return f"{value} ({db_params.MODE_NAMES.get(value, '?')})"
    if key == "proto" and isinstance(value, int):
        return f"{value} ({db_params.PROTO_NAMES.get(value, '?')})"
    return repr(value)


def format_node(info: NodeInfo) -> str:
    """Человекочитаемая сводка по узлу."""
    lines = [f"== {info.port} =="]
    if info.chip:
        lines.append(f"  чип:    {info.chip.chip_pretty or info.chip.chip or '?'}"
                     + (f"  chip-id: {info.chip.chip_id}" if info.chip.chip_id else "")
                     + (f"  MAC: {info.chip.mac}" if info.chip.mac else ""))
    if info.settings is not None:
        lines.append("  настройки (NVS namespace `settings`):")
        for key in db_params.PARAM_SPECS:
            if key in info.settings:
                shown = db_params.redact({key: info.settings[key]})[key]
                lines.append(f"    {key:15} = {shown if not isinstance(shown, (int, float)) else _display_value(key, shown)}")
        for key, value in info.extra_keys.items():
            lines.append(f"    {key:15} = {value!r} (вне таблицы)")
    if info.http_info:
        vi = info.http_info
        lines.append(f"  http:   прошивка {vi.get('major_version')}.{vi.get('minor_version')}.{vi.get('patch_version')}"
                     f" (build {vi.get('db_build_version')}), MAC {vi.get('esp_mac')}")
    for err in info.errors:
        lines.append(f"  ошибка: {err}")
    return "\n".join(lines)
