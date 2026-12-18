"""fleet provision — применить настройки к узлу БЕЗ веб-морды.

Два способа (оба реализованы):
  1. nvs (по умолчанию, работает всегда): собрать NVS-образ с namespace
     `settings` (nvs_image) и прошить esptool'ом в раздел nvs (0x9000, 0x6000).
     Не трогает прошивку и раздел phy_init. Секрет/режим/baud — одним махом;
     опционально read-back проверка.
  2. http (когда узел в Wi-Fi-режиме): POST /api/settings JSON — прошивка сама
     сохранит настройки в NVS и перезагрузится.

Пакетная настройка всех узлов одинаково — обходом --all в cli.py.
"""

from __future__ import annotations

import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import db_params
import httpapi
import nvs_image
from esptool_client import (Esptool, FlashImage, NVS_PARTITION_OFFSET,
                            NVS_PARTITION_SIZE)


@dataclass
class ProvisionResult:
    port: str
    method: str                 # 'nvs' | 'http'
    settings: dict = field(default_factory=dict)
    ok: bool = False
    verified: bool = False
    log: list[str] = field(default_factory=list)


def provision_nvs(port: str, settings: dict, esptool: Esptool | None = None,
                  verify: bool = True,
                  image_size: int = NVS_PARTITION_SIZE,
                  on_log=None) -> ProvisionResult:
    """Прошить настройки в раздел nvs; при verify=True — прочитать и сверить.

    on_log — колбэк (строка) для стриминга лога по мере появления.
    """
    result = ProvisionResult(port=port, method="nvs", settings=dict(settings))

    def emit(line: str) -> None:
        result.log.append(line)
        if on_log is not None:
            on_log(line)

    items = db_params.items_for_nvs(settings)
    image = nvs_image.build_image(items, size=image_size)

    esptool = esptool or Esptool()
    with tempfile.TemporaryDirectory() as td:
        img_path = Path(td) / "settings_nvs.bin"
        img_path.write_bytes(image)
        emit(f"nvs-образ: {len(image)} байт, {len(items)} параметров")
        # Прошиваем ТОЛЬКО раздел nvs (0x9000): erase_flash всего чипа не нужен
        wr = esptool.write_flash(
            port, [], [FlashImage(addr=NVS_PARTITION_OFFSET, path=str(img_path))],
            [img_path], extra=["--before", "default_reset", "--after", "hard_reset"])
        emit("write-flash nvs: " + ("ok" if wr.ok else f"ошибка: {wr.output.strip()[-200:]}"))
        if not wr.ok:
            return result

        if verify:
            dump_path = Path(td) / "nvs_readback.bin"
            rd = esptool.read_flash(port, NVS_PARTITION_OFFSET, image_size, dump_path)
            if not rd.ok:
                emit("verify: не удалось прочитать раздел: " + rd.output.strip()[-200:])
                return result
            try:
                items_back = nvs_image.parse_image(dump_path.read_bytes())
            except nvs_image.NvsError as e:
                emit(f"verify: образ не парсится: {e}")
                return result
            back = {it.key: it.value for it in items_back}
            mismatch = {k: (v, back.get(k)) for k, v in settings.items()
                        if str(back.get(k)) != str(v)}
            if mismatch:
                emit(f"verify: расхождения: {mismatch}")
                return result
            result.verified = True
            emit(f"verify: ok, прочитано {len(back)} ключей")
    result.ok = True
    return result


def provision_http(host: str, settings: dict,
                   timeout: float = 10.0, on_log=None) -> ProvisionResult:
    """Применить настройки через HTTP API (узел перезагрузится)."""
    result = ProvisionResult(port=host, method="http", settings=dict(settings))

    def emit(line: str) -> None:
        result.log.append(line)
        if on_log is not None:
            on_log(line)

    payload = db_params.settings_to_json(settings)
    try:
        resp = httpapi.post_settings(host, payload, timeout=timeout)
    except httpapi.HttpApiError as e:
        emit(str(e))
        return result
    emit(f"http: {resp.get('msg', resp)}")
    result.ok = resp.get("status") == "success"
    result.verified = result.ok
    return result
