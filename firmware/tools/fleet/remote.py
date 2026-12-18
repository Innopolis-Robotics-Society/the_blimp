"""Удалённое обслуживание узлов сети: перезагрузка и OTA-прошивка — без USB.

Общий код CLI (`fleet reboot`, `fleet ota`, `fleet flash --via http`) и
веб-слоя: функции принимают колбэки on_log(строка) и
on_progress(доля 0..1, стадия) и возвращают dataclass-результаты.

Транспорты (каким способом обслужить узел):

  * http   — узел уже в сети (Wi-Fi AP/STA, известен его IP/DNS):
             reboot через HTTP API, OTA-загрузка app-образа (наша прошивка).
  * serial — serial-порт (/dev/ttyACM*) или serial-over-IP URL
             (rfc2217://host:port, socket://host:port): полная прошивка
             esptool'ом через сетевой шлюз esp_rfc2217_server — физический
             доступ к USB не нужен.

Что умеет DroneBridge for ESP32 v2.4.1 (см. backlog/fleet-ota.md):
  * перезагрузка по HTTP — ДА, неявно: POST /api/settings сохраняет
    настройки и перезагружает узел («Settings changed! Rebooting ...» ->
    esp_restart()), поэтому перепост текущих настроек = перезагрузка;
  * OTA по сети — НЕТ: нет esp_ota, единственный app-раздел factory,
    HTTP API не принимает загрузку прошивки. Лучший доступный путь —
    прошивка через serial-over-IP (rfc2217), либо USB.

OTA-протокол нашей будущей прошивки узлов (реализован клиент здесь):
  GET  /api/system/info  -> {"capabilities": ["ota", "reboot"], ...}
  POST /api/system/reboot -> {"status": "success"} -> esp_restart()
  POST /api/firmware      -> app-образ (octet-stream) -> esp_ota -> reboot
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from pathlib import Path

import flasher
import httpapi
import nodes as nodes_mod
from esptool_client import Esptool, EsptoolError, find_release_dir, parse_flash_args, resolve_image_file

# имена семейств прошивок по ответу GET /api/system/info
FW_DRONEBRIDGE = "dronebridge"
FW_BLIMP = "blimp"
FW_UNKNOWN = "unknown"

# адрес app-раздела в разметке ESP-IDF / DroneBridge (flash_args.txt)
APP_PARTITION_OFFSET = 0x10000

# версия формата OTA-протокола нашей прошивки (см. docstring)
OTA_PROTOCOL_VERSION = 1

LIMITATION_DRONEBRIDGE = (
    "DroneBridge for ESP32 v2.4.1 не поддерживает OTA по сети: в исходниках "
    "нет esp_ota/esp_https_ota, в partitions.csv единственный app-раздел "
    "factory (без ota_0/ota_1), HTTP API не принимает загрузку прошивки "
    "(страницы/endpoint обновления нет). Обновить прошивку узла без "
    "физического доступа к USB можно только через serial-over-IP: на машине, "
    "подключённой к узлу, запустите `esp_rfc2217_server /dev/ttyACM0 4001` "
    "(входит в esptool) и пропишите узлу в nodes.csv порт "
    "rfc2217://<host>:4001 — `fleet ota <узел>` прошьёт его по сети. "
    "Полноценный HTTP OTA будет в нашей прошивке узлов "
    "(план: backlog/fleet-ota.md)."
)


class RemoteError(Exception):
    """Узел недоступен / нет подходящего транспорта / ошибка обслуживания."""


# ---------------------------------------------------------------- структуры


@dataclass
class RebootResult:
    """Итог перезагрузки узла."""
    target: str
    host: str = ""
    ok: bool = False
    method: str = ""        # 'api' (POST /api/system/reboot) | 'settings' (POST /api/settings)
    verified: bool = False  # наблюдали «узел пропал -> вернулся»
    log: list[str] = field(default_factory=list)


@dataclass
class OtaCapability:
    """Что узел умеет в сети (по GET /api/system/info)."""
    host: str
    supported: bool = False
    firmware: str = FW_UNKNOWN
    version: str = ""
    reason: str = ""        # при supported=False: почему и что делать
    info: dict = field(default_factory=dict)


@dataclass
class OtaResult:
    """Итог обновления прошивки узла (http или serial)."""
    target: str
    ok: bool = False
    method: str = ""        # 'http' | 'serial' | 'unsupported'
    image: str = ""
    version_before: str = ""
    version_after: str = ""
    bytes_sent: int = 0
    verified: bool = False
    log: list[str] = field(default_factory=list)


def _emit(log: list[str], on_log, line: str) -> None:
    log.append(line)
    if on_log is not None:
        on_log(line)


def _prog(on_progress, fraction: float, stage: str) -> None:
    if on_progress is not None:
        on_progress(fraction, stage)


# ---------------------------------------------------------------- опрос узла


def detect_firmware(info: dict) -> str:
    """Семейство прошивки по ответу GET /api/system/info."""
    if "capabilities" in info or info.get("firmware") == FW_BLIMP:
        return FW_BLIMP
    if "db_build_version" in info or "esp_chip_model" in info:
        return FW_DRONEBRIDGE
    return FW_UNKNOWN


def firmware_version(info: dict) -> str:
    """Строка версии из info-ответа (любого семейства прошивок)."""
    if "major_version" in info:
        return (f"{info.get('major_version')}.{info.get('minor_version')}"
                f".{info.get('patch_version')} (build {info.get('db_build_version')})")
    return str(info.get("version", ""))


def probe_info(host: str, timeout: float = httpapi.DEFAULT_TIMEOUT) -> dict:
    """GET /api/system/info; RemoteError при недоступности."""
    try:
        return httpapi.get_system_info(host, timeout=timeout)
    except httpapi.HttpApiError as e:
        raise RemoteError(str(e)) from e


def ota_capability(host: str, timeout: float = httpapi.DEFAULT_TIMEOUT,
                   info: dict | None = None) -> OtaCapability:
    """Поддерживает ли узел OTA-загрузку прошивки по HTTP."""
    cap = OtaCapability(host=host)
    try:
        cap.info = info if info is not None else probe_info(host, timeout=timeout)
    except RemoteError as e:
        cap.reason = f"узел не отвечает по HTTP: {e}"
        return cap
    cap.firmware = detect_firmware(cap.info)
    cap.version = firmware_version(cap.info)
    caps = cap.info.get("capabilities", [])
    if "ota" in caps:
        cap.supported = True
        return cap
    if cap.firmware == FW_DRONEBRIDGE:
        cap.reason = LIMITATION_DRONEBRIDGE
    else:
        cap.reason = ("прошивка узла не заявляет OTA (нет \"ota\" в "
                      "capabilities ответа /api/system/info)")
    return cap


# ---------------------------------------------------------------- перезагрузка


def _wait_restart(host: str, *, log: list[str], on_log, on_progress,
                  timeout: float, down_timeout: float, up_timeout: float,
                  poll_interval: float = 0.25) -> bool:
    """Наблюдать перезагрузку: дождаться «узел пропал», затем «вернулся»."""
    _emit(log, on_log, f"ждём перезагрузки (не более {down_timeout:.0f}+{up_timeout:.0f} с)")
    down_seen = False
    deadline = time.monotonic() + down_timeout
    while time.monotonic() < deadline:
        try:
            probe_info(host, timeout=timeout)
        except RemoteError:
            down_seen = True
            break
        time.sleep(poll_interval)
    if not down_seen:
        _emit(log, on_log, "перезагрузка не наблюдалась: узел не пропадал "
                           "(ответ от POST получен, но перезагрузка не подтверждена)")
        return False
    _emit(log, on_log, "узел ушёл на перезагрузку")
    _prog(on_progress, 0.85, "reboot")
    deadline = time.monotonic() + up_timeout
    while time.monotonic() < deadline:
        try:
            probe_info(host, timeout=timeout)
        except RemoteError:
            time.sleep(poll_interval)
            continue
        _emit(log, on_log, "узел снова отвечает")
        _prog(on_progress, 1.0, "reboot")
        return True
    _emit(log, on_log, f"узел не вернулся за {up_timeout:.0f} с")
    return False


def reboot_node(host: str, *, timeout: float = httpapi.DEFAULT_TIMEOUT,
                wait: bool = True, down_timeout: float = 15.0,
                up_timeout: float = 30.0, poll_interval: float = 0.25,
                on_log=None, on_progress=None) -> RebootResult:
    """Удалённая перезагрузка узла через его HTTP API (без USB).

    Способы (по приоритету):
      1. POST /api/system/reboot — endpoint нашей прошивки (capabilities);
      2. POST /api/settings с текущими настройками — обходной путь для
         DroneBridge: save-and-reboot поведение прошивки (настройки те же,
         ничего не меняется, узел перезагружается через ~2 с).

    wait=True — дождаться «пропал -> вернулся» (verified=True).
    """
    result = RebootResult(target=host, host=host)
    log = result.log
    _emit(log, on_log, f"перезагрузка {host}")
    _prog(on_progress, 0.1, "reboot")

    try:
        info = probe_info(host, timeout=timeout)
    except RemoteError as e:
        _emit(log, on_log, f"ошибка: {e}")
        return result
    caps = info.get("capabilities", [])
    _emit(log, on_log, f"прошивка: {detect_firmware(info)} {firmware_version(info)}".rstrip())

    if "reboot" in caps:
        result.method = "api"
        _emit(log, on_log, "POST /api/system/reboot")
        try:
            resp = httpapi.post_reboot(host, timeout=timeout)
        except httpapi.HttpApiError as e:
            _emit(log, on_log, f"ошибка: {e}")
            return result
        result.ok = resp.get("status") == "success"
    else:
        result.method = "settings"
        _emit(log, on_log, "POST /api/settings (текущие настройки — save-and-reboot "
                           "поведение DroneBridge)")
        try:
            settings = httpapi.get_settings(host, timeout=timeout)
            resp = httpapi.post_settings(host, settings, timeout=timeout)
        except httpapi.HttpApiError as e:
            _emit(log, on_log, f"ошибка: {e}")
            return result
        result.ok = resp.get("status") == "success"
        _emit(log, on_log, f"ответ: {resp.get('msg', resp)}")

    if not result.ok:
        _emit(log, on_log, "узел не принял команду перезагрузки")
        return result
    _prog(on_progress, 0.3, "reboot")
    if wait:
        result.verified = _wait_restart(
            host, log=log, on_log=on_log, on_progress=on_progress,
            timeout=timeout, down_timeout=down_timeout, up_timeout=up_timeout,
            poll_interval=poll_interval)
    return result


# ---------------------------------------------------------------- OTA по HTTP


def resolve_app_image(fw: str, *, variant: str | None = None,
                      chip: str | None = None,
                      release_root: Path | None = None) -> Path:
    """App-образ для OTA-загрузки: файл .bin / каталог бинарей / 'dronebridge'.

    Из каталога берётся запись flash_args.txt с адресом app-раздела (0x10000)
    либо одиночный .bin.
    """
    if fw == "dronebridge":
        variant_dir = find_release_dir(variant or chip or "esp32s3",
                                       root=release_root)
    else:
        p = Path(fw)
        if p.is_file():
            return p
        if not p.is_dir():
            raise RemoteError(f"--fw: {p} не найден (нужен app-образ .bin или каталог)")
        variant_dir = p
    flash_args = variant_dir / "flash_args.txt"
    if flash_args.exists():
        _, images = parse_flash_args(flash_args.read_text())
        for img in images:
            if img.addr == APP_PARTITION_OFFSET:
                return resolve_image_file(variant_dir, img.path)
    bins = sorted(variant_dir.glob("*.bin"))
    if len(bins) == 1:
        return bins[0]
    raise RemoteError(f"не найден app-образ в {variant_dir}: нужен flash_args.txt "
                      "с адресом 0x10000 либо единственный .bin")


def _chip_from_info(info: dict) -> str:
    """'ESP32-S3' (esp_chip_model) -> 'esp32s3' (имя варианта релиза)."""
    model = str(info.get("esp_chip_model", ""))
    return model.lower().replace("-", "")


def ota_http(host: str, image: Path, *, target: str = "",
             timeout: float = httpapi.DEFAULT_UPLOAD_TIMEOUT,
             wait: bool = True, down_timeout: float = 15.0,
             up_timeout: float = 30.0, poll_interval: float = 0.25,
             http_timeout: float = httpapi.DEFAULT_TIMEOUT,
             on_log=None, on_progress=None,
             info: dict | None = None) -> OtaResult:
    """OTA-загрузка app-образа узлу по HTTP (POST /api/firmware).

    Прогресс — on_progress(доля, "upload"); после успешной загрузки узел
    перезагружается, при wait=True это проверяется (verified).
    """
    result = OtaResult(target=target or host, method="http", image=str(image))
    log = result.log
    image = Path(image)
    size = image.stat().st_size
    _emit(log, on_log, f"OTA по HTTP: {image.name} ({size} байт) -> http://{host}/api/firmware")

    def progress(sent: int, total: int) -> None:
        result.bytes_sent = sent
        _prog(on_progress, 0.1 + 0.7 * (sent / total if total else 1.0), "upload")

    try:
        if info is None:
            info = probe_info(host, timeout=http_timeout)
        result.version_before = firmware_version(info)
        resp = httpapi.post_firmware(host, image, timeout=timeout,
                                     on_progress=progress)
    except (RemoteError, httpapi.HttpApiError, OSError) as e:
        _emit(log, on_log, f"ошибка: {e}")
        return result
    result.ok = resp.get("status") == "success"
    _emit(log, on_log, f"ответ: {resp.get('msg') or resp.get('status') or resp}")
    if not result.ok:
        return result
    if "version" in resp:
        result.version_after = str(resp["version"])
    _prog(on_progress, 0.8, "verify")
    if wait:
        result.verified = _wait_restart(
            host, log=log, on_log=on_log, on_progress=on_progress,
            timeout=http_timeout, down_timeout=down_timeout,
            up_timeout=up_timeout, poll_interval=poll_interval)
        if result.verified and not result.version_after:
            try:
                result.version_after = firmware_version(probe_info(host, timeout=http_timeout))
            except RemoteError:
                pass
    return result


# ---------------------------------------------------------------- общий диспетчер


def _dispatch(node: nodes_mod.NodeDef, *, fw: str, variant: str | None,
              via: str, erase: bool, esptool: Esptool | None,
              release_root: Path | None, host: str | None,
              timeout: float, wait: bool, down_timeout: float,
              up_timeout: float, poll_interval: float,
              on_log, on_progress) -> OtaResult:
    """Выбрать транспорт и обновить прошивку узла (общее для flash/ota)."""
    log: list[str] = []
    http_host = host or node.host
    label = node.name or (node.port or http_host)

    # 1. HTTP: узел уже в сети и его прошивка умеет OTA-загрузку
    if via in ("auto", "http") and http_host:
        try:
            info = probe_info(http_host, timeout=min(timeout, httpapi.DEFAULT_TIMEOUT))
        except RemoteError as e:
            if via == "http":
                _emit(log, on_log, f"ошибка: {e}")
                return OtaResult(target=label, method="http", log=log)
            _emit(log, on_log, f"HTTP API {http_host} недоступен ({e}) — "
                               "пробуем следующий транспорт")
            info = None
        if info is not None:
            cap = ota_capability(http_host, info=info)
            if cap.supported:
                try:
                    image = resolve_app_image(fw, variant=variant,
                                              chip=_chip_from_info(info),
                                              release_root=release_root)
                except (RemoteError, EsptoolError) as e:
                    _emit(log, on_log, f"ошибка: {e}")
                    return OtaResult(target=label, method="http", log=log)
                _emit(log, on_log, f"транспорт: HTTP OTA ({http_host}), "
                                   f"прошивка {cap.firmware} {cap.version}".rstrip())
                result = ota_http(
                    http_host, image, target=label, timeout=timeout, wait=wait,
                    down_timeout=down_timeout, up_timeout=up_timeout,
                    poll_interval=poll_interval,
                    http_timeout=min(timeout, httpapi.DEFAULT_TIMEOUT),
                    on_log=on_log, on_progress=on_progress, info=info)
                result.log = log + result.log
                return result
            if via == "http":
                _emit(log, on_log, f"HTTP OTA недоступен: {cap.reason}")
                return OtaResult(target=label, method="unsupported", log=log)

    # 2. serial или serial-over-IP (rfc2217:// и т.п.)
    if via in ("auto", "serial") and node.port:
        transport = ("serial-over-IP" if nodes_mod.is_network_port(node.port)
                     else "serial (USB/UART)")
        _emit(log, on_log, f"транспорт: {transport} ({node.port})")
        fr = flasher.flash_node(node.port, fw=fw, variant=variant, esptool=esptool,
                                release_root=release_root, erase=erase,
                                on_log=lambda line: _emit(log, on_log, line),
                                on_progress=on_progress)
        if fr.ok and not erase:
            _emit(log, on_log, "erase-flash не выполнялся: настройки (nvs) сохранены")
        return OtaResult(target=label, method="serial", image=str(fr.variant_dir),
                         ok=fr.ok, log=log)

    # 3. подходящего транспорта нет
    if via == "serial":
        _emit(log, on_log, f"узел {label!r}: serial-порт не задан "
                           "(нужен USB или serial-over-IP в nodes.csv)")
        return OtaResult(target=label, method="unsupported", log=log)
    if http_host:
        cap = ota_capability(http_host, timeout=min(timeout, httpapi.DEFAULT_TIMEOUT))
        _emit(log, on_log, f"HTTP OTA недоступен: {cap.reason}")
        return OtaResult(target=label, method="unsupported", log=log)
    _emit(log, on_log, f"узел {label!r}: нет ни serial-порта, ни host — "
                       "задайте их в nodes.csv")
    return OtaResult(target=label, method="unsupported", log=log)


def flash_node(node, *, fw: str = "dronebridge", variant: str | None = None,
               via: str = "auto", erase: bool = True,
               esptool: Esptool | None = None,
               release_root: Path | None = None, host: str | None = None,
               timeout: float = httpapi.DEFAULT_UPLOAD_TIMEOUT, wait: bool = True,
               down_timeout: float = 15.0, up_timeout: float = 30.0,
               poll_interval: float = 0.25,
               on_log=None, on_progress=None) -> OtaResult:
    """Полная прошивка узла (fleet flash): serial/serial-over-IP или HTTP OTA.

    node — NodeDef или имя/порт/адрес. via: auto | serial | http.
    erase — стирать flash перед записью (serial-транспорт; для HTTP OTA
    неприменимо — OTA-загрузка меняет только app-образ).
    """
    target = node if isinstance(node, nodes_mod.NodeDef) else nodes_mod.resolve_target(str(node))
    return _dispatch(target, fw=fw, variant=variant, via=via, erase=erase,
                     esptool=esptool, release_root=release_root, host=host,
                     timeout=timeout, wait=wait, down_timeout=down_timeout,
                     up_timeout=up_timeout, poll_interval=poll_interval,
                     on_log=on_log, on_progress=on_progress)


def ota_node(node, *, fw: str = "dronebridge", variant: str | None = None,
             via: str = "auto", esptool: Esptool | None = None,
             release_root: Path | None = None, host: str | None = None,
             timeout: float = httpapi.DEFAULT_UPLOAD_TIMEOUT, wait: bool = True,
             down_timeout: float = 15.0, up_timeout: float = 30.0,
             poll_interval: float = 0.25,
             on_log=None, on_progress=None) -> OtaResult:
    """OTA-обновление прошивки узла (fleet ota): по сети, настройки сохраняются.

    Транспорты: HTTP OTA (наша прошивка) либо serial-over-IP/USB без стирания
    flash (раздел nvs не перезаписывается). node — NodeDef или имя/порт/адрес.
    """
    target = node if isinstance(node, nodes_mod.NodeDef) else nodes_mod.resolve_target(str(node))
    return _dispatch(target, fw=fw, variant=variant, via=via, erase=False,
                     esptool=esptool, release_root=release_root, host=host,
                     timeout=timeout, wait=wait, down_timeout=down_timeout,
                     up_timeout=up_timeout, poll_interval=poll_interval,
                     on_log=on_log, on_progress=on_progress)
