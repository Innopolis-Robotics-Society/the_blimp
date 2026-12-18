"""Спецификация настроек DroneBridge for ESP32 v2.4.1 (NVS namespace `settings`).

Составлено по исходникам прошивки (github.com/DroneBridge/ESP32, тег v2.4.1):
  - main/db_parameters.h — enum'ы E_DB_WIFI_MODE / E_DB_SERIAL_PROTOCOL;
  - main/db_parameters.c — имена ключей NVS (db_name), типы, диапазоны,
    имена MAVLink-параметров (mav_t.param_name);
  - main/db_espnow_binding.c — секрет ESP-NOW (43 символа Base64URL).

Значения enum'ов (цитаты из db_parameters.h):
  enum E_DB_WIFI_MODE {
    DB_WIFI_MODE_AP = 1, DB_WIFI_MODE_STA = 2, DB_WIFI_MODE_AP_LR = 3,
    DB_WIFI_MODE_ESPNOW_AIR = 4, DB_WIFI_MODE_ESPNOW_GND = 5,
    DB_BLUETOOTH_MODE = 6, DB_WIFI_MODE_END = 7 };
  enum E_DB_SERIAL_PROTOCOL {
    DB_SERIAL_PROTOCOL_MSPLTM = 1,
    DB_SERIAL_PROTOCOL_MAVLINK = 4,
    DB_SERIAL_PROTOCOL_TRANSPARENT = 5 };
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

# ---------------------------------------------------------------- enum'ы

# имя -> значение NVS `esp32_mode` (u8)
ESP32_MODES = {
    "ap": 1,            # Wi-Fi AP (802.11b)
    "sta": 2,           # Wi-Fi клиент (b + LR)
    "ap_lr": 3,         # Wi-Fi LR (802.11b)
    "espnow_air": 4,    # ESP-NOW, бортовой (broadcasting) режим
    "espnow_gnd": 5,    # ESP-NOW, наземная станция
    "ble": 6,           # Bluetooth BLE
}
MODE_NAMES = {v: k for k, v in ESP32_MODES.items()}

# имя -> значение NVS `proto` (u8)
SERIAL_PROTOS = {
    "mspltm": 1,
    "mavlink": 4,
    "transparent": 5,
}
PROTO_NAMES = {v: k for k, v in SERIAL_PROTOS.items()}

# ---------------------------------------------------------------- таблица параметров


@dataclass(frozen=True)
class ParamSpec:
    """Описание одного NVS-ключа namespace `settings`."""
    key: str
    encoding: str        # 'string', 'u8', 'u16', 'i32'
    mav_name: str        # имя MAVLink-параметра (PARAM_SET), '' если не выставляется
    default: object      # значение по умолчанию из прошивки
    min: object          # для чисел — минимум, для строк — минимальная длина
    max: object          # для чисел — максимум, для строк — максимальная длина (без NUL)

    @property
    def is_string(self) -> bool:
        return self.encoding == "string"


def _p(key, encoding, mav_name, default, mn, mx):
    return ParamSpec(key, encoding, mav_name, default, mn, mx)


# Порядок как в db_params[] (main/db_parameters.c), значения — из той же таблицы
PARAM_SPECS: dict[str, ParamSpec] = {p.key: p for p in [
    _p("ssid", "string", "SYS_SSID", "DroneBridge for ESP32", 1, 32),
    _p("wifi_pass", "string", "SYS_PASS", "dronebridge", 7, 63),
    _p("espnow_secret", "string", "SYS_ESPNOWPASS", "", 0, 43),
    _p("ap_ip", "string", "WIFI_AP_IP", "192.168.2.1", 8, 15),
    _p("ip_sta", "string", "WIFI_STA_IP", "", 0, 15),
    _p("ip_sta_gw", "string", "WIFI_STA_GW", "", 0, 15),
    _p("ip_sta_netmsk", "string", "WIFI_STA_NETM", "", 0, 15),
    _p("udp_client_ip", "string", "WIFI_UDP_IP", "", 0, 15),
    _p("wifi_hostname", "string", "WIFI_HOSTNAME", "DroneBridgeESP32", 1, 31),
    _p("esp32_mode", "u8", "SYS_ESP32_MODE", 1, 1, 6),
    _p("wifi_chan", "u8", "WIFI_AP_CHANNEL", 6, 1, 13),
    _p("wifi_en_gn", "u8", "WIFI_EN_GN", 0, 0, 1),
    _p("ant_use_ext", "u8", "RADIO_EN_EXT_ANT", 0, 0, 1),
    _p("baud", "i32", "SERIAL_BAUD", 57600, 1200, 5000000),
    _p("gpio_tx", "u8", "SERIAL_TX_PIN", 0, 0, 48),
    _p("gpio_rx", "u8", "SERIAL_RX_PIN", 0, 0, 48),
    _p("gpio_rts", "u8", "SERIAL_RTS_PIN", 0, 0, 48),
    _p("gpio_cts", "u8", "SERIAL_CTS_PIN", 0, 0, 48),
    _p("rts_thresh", "u8", "SERIAL_RTS_THRES", 127, 0, 127),
    _p("proto", "u8", "SERIAL_TEL_PROTO", 4, 1, 5),
    _p("trans_pack_size", "u16", "SERIAL_PACK_SIZE", 576, 1, 1023),
    _p("serial_timeout", "u16", "SERIAL_T_OUT_MS", 20, 1, 65535),
    _p("ltm_per_packet", "u8", "SERIAL_LTM_PACK", 2, 1, 5),
    _p("radio_dis_onarm", "u8", "RADIO_DIS_ON_ARM", 0, 0, 1),
    _p("udp_client_port", "u16", "WIFI_UDP_CPORT", 0, 0, 65535),
    _p("rep_rssi_dbm", "u8", "RADIO_RSSI_DBM", 1, 0, 1),
    _p("espnow_air2air", "u8", "ESPNOW_AIR2AIR", 0, 0, 1),
]}

# Секрет по умолчанию хранится в репозитории (см. backlog/fleet-tool.md)
DEFAULT_SECRET_FILE = Path(__file__).resolve().parents[1] / "logs" / "espnow-secret.txt"
_SECRET_RE = re.compile(r"^[A-Za-z0-9\-_]{43}$")


class ParamError(Exception):
    """Некорректное имя/значение настройки."""


# ---------------------------------------------------------------- значения


def _parse_enum_value(key: str, raw: str, table: dict[str, int]) -> int:
    low = raw.strip().lower()
    if low in table:
        return table[low]
    try:
        num = int(low, 0)
    except ValueError:
        raise ParamError(f"{key}: неизвестное значение {raw!r} (ожидается {sorted(table)} или число)") from None
    if num not in table.values():
        raise ParamError(f"{key}: значение {num} вне enum {sorted(table.values())}")
    return num


def parse_value(key: str, raw: object) -> object:
    """Привести строковое представление к типу NVS и проверить диапазон.

    Для esp32_mode/proto допускаются имена (espnow_air, mavlink, ...) и числа.
    """
    if key not in PARAM_SPECS:
        raise ParamError(f"неизвестный параметр {key!r} (см. --help / db_params.py)")
    spec = PARAM_SPECS[key]
    if key == "esp32_mode":
        value = _parse_enum_value(key, str(raw), ESP32_MODES)
    elif key == "proto":
        value = _parse_enum_value(key, str(raw), SERIAL_PROTOS)
    elif spec.is_string:
        value = str(raw)
    else:
        try:
            value = int(str(raw), 0)
        except ValueError:
            raise ParamError(f"{key}: ожидается число, получено {raw!r}") from None
    return validate(key, value)


def validate(key: str, value: object) -> object:
    """Проверить тип и диапазон уже приведённого значения."""
    spec = PARAM_SPECS[key]
    if spec.is_string:
        text = str(value)
        if not (spec.min <= len(text) <= spec.max):
            raise ParamError(f"{key}: длина {len(text)} вне [{spec.min}, {spec.max}]")
        return text
    if not (spec.min <= value <= spec.max):
        raise ParamError(f"{key}: значение {value} вне [{spec.min}, {spec.max}]")
    return value


def parse_kv(pairs: list[str]) -> dict[str, object]:
    """Разобрать список 'key=value' в словарь настроек."""
    out: dict[str, object] = {}
    for pair in pairs:
        if "=" not in pair:
            raise ParamError(f"ожидается key=value, получено {pair!r}")
        key, _, raw = pair.partition("=")
        out[key.strip()] = parse_value(key.strip(), raw)
    return out


# ---------------------------------------------------------------- csv/json (формат db_params.csv)


def load_params_csv(path: str | Path) -> dict[str, object]:
    """Загрузить настройки из CSV в формате db_params.csv релиза DroneBridge.

    Строки: key,type,encoding,value; строки type=namespace пропускаются.
    """
    out: dict[str, object] = {}
    for lineno, line in enumerate(Path(path).read_text().splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#") or line.startswith("key,type"):
            continue
        parts = line.split(",")
        if len(parts) < 4:
            raise ParamError(f"{path}:{lineno}: ожидается key,type,encoding,value")
        key, dtype, _encoding, value = parts[0], parts[1], parts[2], ",".join(parts[3:])
        if dtype == "namespace":
            continue
        if dtype != "data":
            raise ParamError(f"{path}:{lineno}: неизвестный type {dtype!r}")
        out[key] = parse_value(key, value)
    return out


def settings_to_json(settings: dict[str, object]) -> dict[str, object]:
    """JSON для HTTP POST /api/settings (ключ = имя NVS, как в db_param_write_all_params_json)."""
    return {k: validate(k, v) for k, v in settings.items()}


def items_for_nvs(settings: dict[str, object]) -> list[tuple]:
    """Элементы (key, value, encoding) для nvs_image.build_image()."""
    items = []
    for key, value in settings.items():
        spec = PARAM_SPECS[key]
        items.append((key, validate(key, value), spec.encoding))
    return items


def redact(settings: dict[str, object]) -> dict[str, object]:
    """Скрыть секретные значения для вывода (wifi_pass, espnow_secret)."""
    out = {}
    for key, value in settings.items():
        if key in ("wifi_pass", "espnow_secret") and value:
            out[key] = f"<скрыто, {len(str(value))} симв.>"
        else:
            out[key] = value
    return out


# ---------------------------------------------------------------- секрет ESP-NOW


def load_secret(path: str | Path | None = None) -> str:
    """Загрузить секрет ESP-NOW (43 символа Base64URL) из файла.

    Формат генерации — main/db_espnow_binding.c:
    alphabet = [A-Za-z0-9-_], 43 символа, без паддинга.
    """
    p = Path(path) if path else DEFAULT_SECRET_FILE
    secret = p.read_text().strip()
    if not _SECRET_RE.match(secret):
        raise ParamError(f"{p}: секрет должен быть 43 символа [A-Za-z0-9-_], получено {len(secret)} симв.")
    return secret


def fleet_defaults(secret: str | None = None) -> dict[str, object]:
    """Настройки узла по умолчанию для нашего проекта.

    esp32_mode = ESP-NOW (AIR=4; для наземной станции — 5), proto = MAVLink,
    baud = 57600; секрет ESP-NOW — общий для всей сети.
    """
    settings = {p.key: p.default for p in PARAM_SPECS.values()}
    settings["esp32_mode"] = ESP32_MODES["espnow_air"]
    settings["proto"] = SERIAL_PROTOS["mavlink"]
    settings["baud"] = 57600
    if secret is not None:
        settings["espnow_secret"] = validate("espnow_secret", secret)
    return settings
