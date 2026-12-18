# fleet-tool — единый инструмент управления сетью ESP-точек

Задача: «через одну точку управлять всей сетью, подключать в неё новые точки,
перепрошивать каждую точку и дебажить всё это» — одной командой, без веб-морд.
Результат: Python-пакет + CLI **`tools/fleet/`** (без внешних зависимостей, кроме
pyserial; pymavlink используется опционально), юнит-тесты
(`python3 -m unittest discover -s tools/fleet/tests` — 119 тестов, все зелёные).

Узлы сети: платы **ESP32-S3** с USB-UART мостом CH343, прошивка
**DroneBridge for ESP32 v2.4.1** (github.com/DroneBridge/ESP32, тег `v2.4.1`).

---

## 1. Что умеет CLI

Запуск: `python3 tools/fleet <подкоманда> [--help]` (также
`python3 tools/fleet/cli.py ...`). Узел задаётся именем из реестра
`tools/fleet/nodes.csv` (`name,port,busid`) либо прямо путём порта
(`/dev/ttyACM0`).

| Подкоманда | Что делает |
|---|---|
| `doctor` | список usbipd-устройств и их attach-статус, serial-порты WSL, **безопасная проверка** каждого порта (жив/мёртв/зомби), рекомендации (`usbipd.exe attach --wsl --busid X-Y` и т.п.) |
| `discover [--all] [--http [HOST]]` | опрос узлов: тип чипа + Chip ID + MAC (esptool), **все текущие настройки** (чтение раздела nvs + парсинг образа), версия прошивки через HTTP (если узел в Wi-Fi) |
| `flash <node\|--all> [--fw dronebridge\|<путь>] [--variant V] [--provision]` | полная прошивка: автоопределение чипа → `erase-flash` → `write-flash` по адресам из `flash_args.txt` релиза; `--fw <путь>` — свой каталог бинарей; `--provision` — сразу применить настройки (одна команда для новой точки) |
| `provision <node\|--all> [--params file.csv] [--set key=value]... [--via nvs\|http]` | применить настройки **без веб-морды**; пакетная одинаковая настройка всех узлов (`--all`); чтение раздела обратно для проверки |
| `monitor <node> [--duration S]` | снять трафик: MAVLink-кадры по типам (pymavlink для имён), CRSF-кадры, **LQ/RSSI/SNR** из CRSF Link Statistics, ошибки CRC, байты/с |
| `link-test [--a P] [--b P] [--frames N]` | тест эфира: валидные MAVLink-кадры (с seq и меткой времени внутри) вгоняются в узел A и слушаются на B, затем наоборот; отчёт pass/fail: доставка %, задержка min/avg/max |
| `cmd <node> raw <hex\|текст> [--hex] [--wait S]` | сырой вывод в узел для отладки + hexdump ответа |

Опции общие: `--esptool` (путь к esptool, по умолчанию
`/home/daniyar/blimp-workspace/blimp-tools-venv/bin/esptool` или `$FLEET_ESPTOOL`), `--baud`
(по умолчанию 57600 — baud прошивки), `--release-root` (каталог релиза
DroneBridge, по умолчанию `/tmp/dbesp32`; если релиза нет — скачивается с
GitHub автоматически).

### Безопасность портов (WSL2/usbipd)

«Зомби»-порт (оставшийся после отвала usbipd) при `open()` уводит процесс в
D-state, из которого его не убить. В `tools/fleet` это лечится так:

* любой `open()` порта — только после `probe_port()`: открытие/закрытие в
  **изолированном подпроцессе** с жёстким таймаутом (`tools/fleet/probe_port.py`);
* обёртка процессов `safeio.run()` по таймауту **не ждёт** завершения
  (kill отправляется, но не ожидается) — зависший подпроцесс просто
  отбрасывается, основной инструмент жив;
* DTR/RTS при открытии — оба ПОДНЯТЫ (дефолт pyserial): безопасное состояние
  для схемы автосброса; оба опущенных дёргают EN и ресетят узел (проверено
  на стенде, см. tools/README.md);
* `doctor` явно помечает зомби-порты и запрещает их открывать.

## 2. Исследование DroneBridge for ESP32 v2.4.1 (по исходникам)

Клон исходников: `git clone https://github.com/DroneBridge/ESP32`, тег
`v2.4.1` (commit «Prepare v2.4.1 release archive», `DB_BUILD_VERSION 23`,
«2.4.1 stable» — main/db_parameters.h).

### 2.1 Enum'ы настроек (main/db_parameters.h)

```c
enum E_DB_WIFI_MODE {
  DB_WIFI_MODE_AP         = 1, // Wi-Fi access point mode with 802.11b mode enabled
  DB_WIFI_MODE_STA        = 2, // Wi-Fi client mode with 802.11b and LR mode enabled
  DB_WIFI_MODE_AP_LR      = 3, // ESP32 WiFi LR Mode 802.11b
  DB_WIFI_MODE_ESPNOW_AIR = 4, // ESP-NOW Mode for broadcasting device
  DB_WIFI_MODE_ESPNOW_GND = 5, // ESP-NOW Mode for GND station
  DB_BLUETOOTH_MODE       = 6, // Bluetooth BLE mode
  DB_WIFI_MODE_END        = 7, // End of enum
};

enum E_DB_SERIAL_PROTOCOL {
    DB_SERIAL_PROTOCOL_MSPLTM = 1,
    DB_SERIAL_PROTOCOL_MAVLINK = 4,
    DB_SERIAL_PROTOCOL_TRANSPARENT = 5
};
```

Значения 2 и 3 у `proto` не используются (в enum отсутствуют). В CLI `fleet`
имена принимаются и как слова: `--set esp32_mode=espnow_air`, `proto=mavlink`.

### 2.2 NVS — ключ настроек (main/db_parameters.c, partitions.csv)

Настройки живут в NVS, namespace **`settings`**, ключи = имена из таблицы
параметров (27 штук, `DB_PARAM_TOTAL_NUM 27`):

```c
db_param_ssid = db_param_init_str_param("ssid", "SYS_SSID", "DroneBridge for ESP32", 1, MAX_SSID_LEN);
db_param_pass = db_param_init_str_param("wifi_pass", "SYS_PASS", "dronebridge", 7, 64);
// Optional generated ESP-NOW secret. An empty value keeps legacy ESP-NOW pairs on wifi_pass.
db_param_espnow_link_secret = db_param_init_str_param("espnow_secret", "SYS_ESPNOWPASS", "", 0, 44);
```

Полная таблица (ключ NVS / тип / MAVLink-имя / диапазон) воспроизведена в
`tools/fleet/db_params.py` — она же используется для валидации в CLI. Типы:
`ssid`, `wifi_pass`, `espnow_secret`, `ap_ip`, `ip_sta*`, `udp_client_ip`,
`wifi_hostname` — строки; `esp32_mode`, `wifi_chan`, `wifi_en_gn`, `ant_use_ext`,
`gpio_*`, `rts_thresh`, `proto`, `ltm_per_packet`, `radio_dis_onarm`,
`rep_rssi_dbm`, `espnow_air2air` — u8; `trans_pack_size`, `serial_timeout`,
`udp_client_port` — u16; `baud` — i32.

Раздел (partitions.csv):

```
nvs,      data, nvs,     0x9000,  0x6000,
```

**Вывод: настройки можно накатить программно, прошив NVS-образ по адресу
0x9000 (размер 0x6000) через esptool `write-flash`** — без веб-морды и без
смены прошивки. Это и реализовано в `fleet provision` (способ `--via nvs`).

Формат NVS-образа реализован в `tools/fleet/nvs_image.py` (генератор + парсер,
чистый Python) и **побайтно сверен с официальным `nvs_partition_gen.py` из
ESP-IDF** — golden-тест `tests/test_nvs_image.py::test_byte_identical_to_official_generator`.
Чтение раздела обратно (`fleet discover`, verify в provision) использует тот же
парсер, так что «что записали — то и видим».

Секрет ESP-NOW: 43 символа, алфавит Base64URL — цитата из
main/db_espnow_binding.c:

```c
#define DB_BIND_SECRET_LEN 43U
/** Generates an ASCII Base64URL-compatible random link secret without padding. */
static const char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
```

Наш секрет сети — `firmware/tools/logs/espnow-secret.txt` (43 символа,
соответствует формату); `fleet provision` подставляет его по умолчанию.
Если секрет пуст — прошивка использует `wifi_pass` (legacy-пары).

MAVLink-параметры: 18 числовых параметров выставляются и через `PARAM_SET`
(`DB_PARAM_MAV_CNT 18`; main/db_mavlink_msgs.c: «Writes the parameter received
via mavlink PARAM_SET to the internal variable and triggers write to NVS»),
но строки (`ssid`, `wifi_pass`, `espnow_secret`) через MAVLink не задать
(«no string support for mavlink ... set to -1 for strings» — db_parameters.h).
Поэтому способ NVS-образа — единственный универсальный.

### 2.3 HTTP API веб-морды (main/http_server.c)

Endpoints (авторизации нет — как в прошивке):

| Метод | Путь | Что делает |
|---|---|---|
| GET | `/api/system/info` | версия (`db_build_version`, `major/minor/patch_version`), `esp_chip_model`, `esp_mac` |
| GET | `/api/system/clients` | подключённые клиенты |
| GET | `/api/system/stats` | статистика |
| GET | `/api/settings` | все настройки JSON (ключ = имя NVS) |
| POST | `/api/settings` | применить настройки: `db_param_read_all_params_json(root); db_write_settings_to_nvs();` → ответ `{"status": "success", "msg": "Settings changed! Rebooting ..."}` → `esp_restart()` |
| POST | `/api/settings/espnow-secret/rotate` | сгенерировать новый секрет ESP-NOW |
| POST/GET | `/api/settings/clients/udp`, `/api/settings/clients/clear_udp` | UDP-клиенты |

Реализовано в `fleet provision --via http` и `fleet discover --http`:
когда узел поднят в Wi-Fi-режиме (AP: `http://192.168.2.1/`), настройки
накатываются POST'ом JSON — прошивка сама сохранит их в NVS и перезагрузится.

## 3. Подключение новой точки одной командой

1. Один раз на Windows (если устройство новое): `usbipd.exe bind --busid X-Y`
   и после каждого переподключения `usbipd.exe attach --wsl --busid X-Y`
   (или `./tools/attach_usb.sh`).
2. В WSL — **одна команда** (прошивка + настройка сети):

```bash
python3 tools/fleet flash /dev/ttyACM3 --provision
```

Это: определит чип (esp32s3) → возьмёт бинари релиза (скачает при необходимости)
→ `erase-flash` → `write-flash` (bootloader@0x0, partition-table@0x8000,
db_esp32@0x10000, www@0x190000) → запишет NVS-образ настроек
(esp32_mode=ESP-NOW, proto=MAVLink, baud=57600, общий секрет сети)
и проверит чтением.

Пакетная настройка всей сети одинаково: `python3 tools/fleet provision --all`.
Именованная точка (реестр `tools/fleet/nodes.csv`: `air5,/dev/ttyACM3,1-9`):
`python3 tools/fleet flash air5 --provision`.

Проверка после подключения: `fleet discover air5` (увидеть режим/настройки),
`fleet link-test` (эфир между точками), `fleet monitor air5` (трафик/LQ).

## 4. Ограничения и непроверенное на железе

**На железе НЕ проверялось** (железо на момент разработки отключено, всё
покрыто юнит-тестами на фикстурах):

* реальный запуск esptool (chip-id/erase/write/read) против живого ESP32-S3;
* реальная запись NVS-образа и чтение её прошивкой (ожидание: формат совместим —
  образ байт-в-байт равен выводу официального генератора, но интеграционный
  прогон не выполнялся);
* реальный эфирный link-test и monitor (код протестирован на фейковых портах и
  синтетических потоках MAVLink/CRSF);
* HTTP-провижининг против живого узла (эндпоинты взяты из исходников v2.4.1);
* поведение usbipd.exe attach/detach и зомби-портов на живой оснастке
  (логика probe изолированным процессом реализована по опыту tools/radio.py);
* авто-скачивание релиза с GitHub (код написан, сеть в среде есть; URL проверен
  через GitHub API: `.../releases/download/v2.4.1/DroneBridge_ESP32_v2_4_1_stable.zip`).

Прочие ограничения:

* `provision --via nvs` перезаписывает весь раздел nvs (транзиентный ключ
  `bind_role` из db_espnow_binding.c и «сырые» чужие ключи будут затёрты);
* `fleet cmd raw` / `monitor` / `link-test` открывают порт в основном процессе —
  **только после** изолированного probe (см. §1); если probe отвалился —
  порт не открывается, инструмент защищён от D-state;
* `link-test` подразумевает, что узлы уже спарены (одинаковый `espnow_secret`
  и канал) и работают в ESP-NOW; для AIR↔AIR может потребоваться
  `espnow_air2air=1`; тест меряет доставку/задержку, но не диагностирует
  причины потерь;
* MAVLink-кадры в `link-test` — валидные HEARTBEAT с маркерами в payload;
  если прошивка настроена на `proto=transparent`, кадры дойдут как сырые байты
  (тест рассчитан на proto=MAVLink);
* статистика `monitor` для CRSF LQ работает, только если приёмник шлёт
  кадры Link Statistics (0x14) в наблюдаемый поток;
* релиз DroneBridge ищется в `/tmp/dbesp32` (эфемерное место WSL) — при
  пропадании скачивается заново; свой каталог: `--release-root`.

## 5. Состав и запуск

```
tools/fleet/
  cli.py, __main__.py        CLI (python3 tools/fleet ...)
  db_params.py               таблица настроек DroneBridge (27 ключей, enum'ы, валидация)
  nvs_image.py               генератор/парсер NVS-образов (байт-совместим с ESP-IDF)
  esptool_client.py          обёртка esptool (chip-id, read-mac, erase/write/read-flash)
  flasher.py                 полная прошивка по flash_args.txt релиза
  provision.py               настройка: NVS-образ в раздел 0x9000 / HTTP POST
  discover.py, httpapi.py    опрос узлов (NVS-дамп, HTTP API)
  monitor.py, crsf.py, mavframes.py   декодирование трафика и статистика
  linktest.py                тест эфира A<->B с задержками
  doctor.py, safeio.py, probe_port.py  usbipd/порты, защита от зомби
  nodes.py, rawcmd.py        реестр узлов, сырой вывод
  tests/                     119 юнит-тестов (unittest + pytest), фикстуры
```

Тесты: `python3 -m unittest discover -s tools/fleet/tests` (или
`python3 -m pytest tools/fleet/tests`). Зависимости: pyserial (лениво),
pymavlink — опционально (для имён MAVLink-сообщений).
