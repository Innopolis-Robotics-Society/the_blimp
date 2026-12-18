# fleet-ota — удалённое обслуживание узлов сети: перезагрузка и OTA без USB

Задача: обслуживать все узлы сети (ESP32-S3 + DroneBridge for ESP32) **удалённо,
без подключения USB**: перезагрузка (`fleet reboot`), обновление прошивки по
сети (`fleet ota`), интеграция в `fleet flash --all`. Результат: общий модуль
**`tools/fleet/remote.py`** + подкоманды CLI + 41 новый юнит-тест (из них 35 —
на HTTP-двойниках узлов; железа нет), всего **242 теста, все зелёные**
(`python3 -m unittest discover -s tools/fleet/tests`).

---

## TL;DR: что умеет DroneBridge, что реализовано

| Возможность | DroneBridge for ESP32 v2.4.1 | Реализация в `fleet` |
|---|---|---|
| Перезагрузка по сети | **неявно**: `POST /api/settings` (save-and-reboot) — только в Wi-Fi режиме | `fleet reboot <node\|--all>` (с верификацией «ушёл → вернулся») |
| OTA-загрузка прошивки по HTTP | **нет** (нет esp_ota, нет endpoint загрузки) | клиент готов (наша прошивка): `fleet ota --via http` |
| Прошивка по сети без USB | **нет** | **да**, через serial-over-IP: `esp_rfc2217_server` + esptool по TCP (`rfc2217://host:port` в nodes.csv) |
| Перезагрузка по MAVLink/serial | **нет** (все команды кроме REQUEST_MESSAGE — UNSUPPORTED) | — (для нашей прошивки запланирован MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN) |
| OTA | есть только в **коммерческой** DLSE-редакции (закрытый код) | план для нашей прошивки — §4 |

**Обновить узел одной командой** (без физического доступа):

```bash
# DroneBridge: на машине рядом с узлом поднять serial-шлюз (один раз):
esp_rfc2217_server /dev/ttyACM0 4001        # из пакета esptool v5.7.0
# в tools/fleet/nodes.csv:  air5,rfc2217://192.168.0.10:4001,,
python3 tools/fleet ota air5                # прошивка по сети, настройки сохраняются

# Наша будущая прошивка узла (HTTP OTA) — одной командой, чисто по сети:
python3 tools/fleet ota air5 --fw build-fw/blimp_node.bin

# Перезагрузка узла в Wi-Fi режиме:
python3 tools/fleet reboot air5             # или: fleet reboot --all
```

---

## 1. Что поддерживает DroneBridge for ESP32 v2.4.1 (по исходникам)

Клон: `https://github.com/DroneBridge/ESP32`, тег `v2.4.1` (commit
«Prepare v2.4.1 release archive», `ed1b9ef`). Проверялась и ветка `master`
(commit `25b3d9c` поверх v2.4.1) — выводы те же.

### 1.1 OTA в прошивке отсутствует

Поиск по всему `main/` (20 файлов .c/.h):

```console
$ grep -rn "esp_ota\|esp_https_ota" main/
(пусто)
```

Ни `esp_ota_begin/write/end`, ни `esp_https_ota`, ни multipart-обработки
загрузки. Разметка flash подтверждает — единственный app-раздел `factory`,
**без `ota_0`/`ota_1` и `otadata`** (partitions.csv):

```
# Name,   Type, SubType, Offset,  Size, Flags
nvs,      data, nvs,     0x9000,  0x6000,
phy_init, data, phy,     0xf000,  0x1000,
factory,  app,  factory, 0x10000, 1536K,
www,      data, spiffs,  ,        0x30000,
```

Даже при появлении endpoint загрузки OTA в такой разметке физически
невозможен — нужна переразметка (см. §4).

### 1.2 HTTP API: полный список endpoints — загрузки прошивки нет

Все обработчики регистрируются в `web_start` (main/http_server.c),
`config.max_uri_handlers = 9`:

| Метод | Путь | Назначение |
|---|---|---|
| GET | `/api/system/info` | версия прошивки, модель чипа, MAC |
| GET | `/api/system/clients` | подключённые клиенты |
| GET | `/api/system/stats` | статистика |
| GET | `/api/settings` | все настройки JSON |
| POST | `/api/settings` | применить настройки → **перезагрузка** |
| POST | `/api/settings/espnow-secret/rotate` | ротация секрета ESP-NOW |
| POST | `/api/settings/clients/udp` | добавить UDP-клиента |
| DELETE | `/api/settings/clients/clear_udp` | очистить UDP-клиентов |
| GET | `/*` | статика веб-морды |

Ни `/update`, ни `/api/firmware`, ни страницы обновления прошивки в
фронтенде (frontend/dronebridge.js) нет. Прошивка официальным
«online flashing tool» (README: «[It is recommended that you use the official
online flashing tool!](https://drone-bridge.com/flasher/)») — это
**USB-прошивка из браузера** (WebSerial): узел должен быть физически
подключён к компьютеру. Т.е. штатных путей обновления по сети в open-source
редакции нет вовсе.

### 1.3 Перезагрузка: неявная, через POST /api/settings

Единственный «сетевой» `esp_restart()` — хендлер сохранения настроек
(main/http_server.c, `settings_post_handler`):

```c
    cJSON *root = cJSON_Parse(buf);
    db_param_read_all_params_json(root);
    db_write_settings_to_nvs();
    ESP_LOGI(TAG, "Settings changed!");
    ...
    const char *resp_str = "{\n"
                           "    \"status\": \"success\",\n"
                           "    \"msg\": \"Settings changed! Rebooting ...\"\n"
                           "  }";
    db_http_resp_sendstr_with_retry(req, resp_str);

    vTaskDelay(pdMS_TO_TICKS(2000));  // wait to allow the website displaying the success message
    esp_restart();
```

Т.е. `POST /api/settings` **всегда** сохраняет настройки и перезагружает
узел через ~2 с — даже если настройки не менялись. Перепост того, что вернул
`GET /api/settings`, — безопасная идемпотентная перезагрузка. Это и
реализовано в `fleet reboot`. Поведение «save-and-reboot» подтверждено и в
README ветки master:

> MAVLink parameter changes take effect on the next cycle without a reboot.
> Saving through the web interface keeps its existing save-and-reboot behavior.

Ограничение: HTTP API работает **только в Wi-Fi режимах** (AP/STA). В
ESP-NOW-режимах (наш дефолт `esp32_mode=ESP-NOW`) у IP-адреса нет, и по
эфиру перезагрузить DroneBridge нечем (см. §1.4). Теоретический обходной
путь: `db_set_radio_status()` перезагружает чип при возврате Wi-Fi после
арминга (`esp_restart(); // enable Wi-Fi/BLE by restarting ESP32`), но он
привязан к `radio_dis_onarm` и событию арма от FC — в инструменте не
используется.

### 1.4 Serial/MAVLink-протокол перезагрузки не реализован

`db_process_mavlink_command` (main/db_mavlink_msgs.c) обрабатывает ровно одну
команду:

```c
    switch (the_command->command) {
        case MAV_CMD_REQUEST_MESSAGE: {
            ...
        }
            break;
        default: {
            fmav_command_ack_t b = {.command = the_command->command,
                    .result = MAV_RESULT_UNSUPPORTED, ...};
            ...
            ESP_LOGW(TAG, "Unsupported MavLink command request: %i - ignoring", the_command->command);
```

`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` попадает в `default` → UNSUPPORTED.
`PARAM_SET` пишет NVS, но не перезагружает (комментарий в db_mavlink_msgs.c:
«For some parameters to become effective the ESP32 still needs to be
rebooted!»). Легаси JSON-протокол DroneBridge (`db_comm_protocol.h`,
`DB_COMM_TYPE_*`) в прошивке v2.4.1 **не реализован** — grep по `main/*.c`
не находит ни одного использования этих констант.

Прочие `esp_restart()` — только физические/локальные события (main.c):
кнопка (сброс настроек, биндинг ESP-NOW, ротация секрета).

### 1.5 OTA есть только в коммерческой DLSE-редакции

README ветки master, раздел «Drone Light Show Edition (DLSE)»:

> Special version that is optimised to work for Drone Shows using Skybrush
> Check drone-bridge.com to get the latest release!
> ...
> - [Open Source Commercial Support Suite](https://github.com/DroneBridge/DLSECommercialSupportSuite)
>   to help you flash, manage & maintain your drones efficiently.
>   **Script your own tools following the given examples using the DLSE API.**
> - **Over The Air (OTA) Updates for the ESP32**

Т.е. OTA заявлен только для закрытой коммерческой DLSE (DroneBridge DLSE
Commercial Support Suite). В open-source DroneBridge for ESP32 — v2.4.1 и
master — OTA нет. Для нашей сети это тупик: закрытую DLSE не берём,
**OTA делаем в нашей прошивке узлов** (§4).

---

## 2. Как обслужить узел одной командой

### 2.1 Перезагрузка — `fleet reboot`

```bash
python3 tools/fleet reboot air5                 # узел из nodes.csv (колонка host)
python3 tools/fleet reboot 192.168.2.1          # напрямую по адресу
python3 tools/fleet reboot --all                # все узлы с host
python3 tools/fleet reboot air5 --http 192.168.2.1 --no-wait
```

Механизм (`tools/fleet/remote.py::reboot_node`):

1. `GET /api/system/info` — опрос и определение прошивки;
2. если прошивка заявляет `capabilities: ["reboot"]` (наша) —
   `POST /api/system/reboot`; иначе (DroneBridge) — `GET /api/settings` →
   `POST /api/settings` с тем же JSON (save-and-reboot, настройки не меняются);
3. верификация: дождаться, пока узел перестанет отвечать (`--down-timeout`,
   по умолчанию 15 с), затем пока снова не ответит (`--up-timeout`, 30 с);
   в CLI — статусы и прогресс (`[reboot] 30%` … `[reboot] 100%`).

Код выхода: 0 — перезагрузка подтверждена; 1 — узел не принял команду или
(при ожидании) перезагрузка не подтверждена. `--no-wait` — только отправить
команду.

### 2.2 Обновление прошивки — `fleet ota`

```bash
python3 tools/fleet ota air5                    # авто-транспорт (см. ниже)
python3 tools/fleet ota --all                   # вся сеть
python3 tools/fleet ota air5 --fw dronebridge           # релиз DroneBridge
python3 tools/fleet ota air5 --fw build-fw/blimp_node.bin   # свой app-образ
python3 tools/fleet ota air5 --via http --fw build-fw/  # принудительно по HTTP
```

`fleet ota` — это **обновление прошивки с сохранением настроек** (в отличие
от `fleet flash`, который перепрошивает начисто). Выбор транспорта
(`--via auto|serial|http`, по умолчанию auto):

| Узел | Транспорт | Что происходит |
|---|---|---|
| в сети, прошивка умеет OTA (наша, `capabilities: ["ota"]`) | **http** | `POST /api/firmware` — потоковая заливка app-образа с прогрессом, затем перезагрузка и проверка |
| задан порт `rfc2217://…`/`socket://…` | **serial-over-IP** | esptool `write-flash` по TCP через шлюз `esp_rfc2217_server`, **без `erase-flash`** (раздел nvs не входит в список образов релиза — настройки сохраняются) |
| задан обычный serial-порт | serial (USB/UART) | то же, без стирания (локальный случай) |
| в сети, DroneBridge, порта нет | — | честный отказ: печатается ограничение §1 и подсказка про serial-over-IP |

Порт-шлюз (для DroneBridge — единственный путь прошивки без физического
доступа). На машине, к которой узел подключён по USB/UART (бортовой
компьютер/Raspberry Pi в поле, USB-хаб у стенда и т.п.):

```bash
esp_rfc2217_server /dev/ttyACM0 4001     # входит в esptool v5.7.0 (esp_rfc2217_server)
```

и в `tools/fleet/nodes.csv`:

```csv
name,port,busid,host
air5,rfc2217://192.168.0.10:4001,,192.168.0.21
```

esptool работает с такими портами нативно (esptool/loader.py:
`self._port = serial.serial_for_url(port, ...)`, в cmds.py есть ветка
`if detect_port.serial_port.startswith("rfc2217:")`), включая управление
DTR/RTS (сброс в ROM-загрузчик) — т.е. это полноценная прошивка по сети.
Дополнительно `fleet discover/monitor/cmd` тоже принимают такие порты
(`safeio`/`probe_port` поддерживают URL, probe для них — TCP-проверка).

Для HTTP-транспорта app-образ берётся из `--fw`:
файл `.bin` → сам образ; каталог → запись `flash_args.txt` с адресом
app-раздела `0x10000` (у DroneBridge это `db_esp32.bin`); `dronebridge` →
релиз с GitHub.

### 2.3 Интеграция в `fleet flash --all`

`fleet flash` теперь работает по тем же транспортам (`--via auto|serial/http`):

* узел с serial-портом (USB или `rfc2217://…`) — полная прошивка
  `erase-flash + write-flash` (как раньше), плюс статусы/прогресс;
* узел **уже в сети** (колонка `host`) — auto пробует HTTP OTA его прошивки
  (для нашей прошивки — обновление по сети без USB); если OTA нет
  (DroneBridge) — падает на serial-порт (если есть) либо печатает ограничение;
* `--provision` по-прежнему работает после serial-прошивки (для HTTP OTA
  пропускается — OTA не трогает настройки).

Реестр `tools/fleet/nodes.csv` расширен: `name,port,busid,host` — порт может
быть serial-over-IP URL, `host` — адрес HTTP API узла (см. nodes.example.csv).
Узел можно задать и без реестра: `fleet reboot 192.168.2.1`.

Статусы/прогресс в CLI — те же колбэки `on_log(строка)` /
`on_progress(доля, стадия)`, что и у `flasher.flash_node`, поэтому
**веб-слой подхватывает без доработок ядра**:

```python
remote.reboot_node(host, on_log=job.emit, on_progress=...)
remote.ota_node(node_def, fw=..., on_log=job.emit, on_progress=...)
remote.flash_node(node_def, ..., on_log=job.emit)   # как flasher.flash_node
remote.ota_capability(host)                          # кнопка «OTA доступно?»
```

---

## 3. Реализация: состав изменений

```
tools/fleet/
  remote.py           НОВЫЙ: общий код удалённого обслуживания (reboot, OTA,
                      диспетчер транспортов http/serial, ожидание перезагрузки)
  httpapi.py          + POST /api/firmware (потоковая загрузка с прогрессом),
                      + POST /api/system/reboot (наша прошивка)
  nodes.py            реестр: колонка host, serial-over-IP URL,
                      resolve_target/resolve_host (прямые адреса 192.168.2.1)
  cli.py              + reboot, + ota; flash: --via/--http/--timeout/--no-wait,
                      сетевой транспорт, статусы/прогресс
  flasher.py          + on_progress(доля, стадия); порт может быть URL
  safeio.py, probe_port.py   поддержка serial-over-IP URL (TCP-probe,
                      serial_for_url без подъёма DTR/RTS)
  nodes.example.csv   колонки port/busid/host, пример rfc2217-узла
  tests/test_remote.py      НОВЫЙ: 35 тестов (двойник узла на http.server:
                      DroneBridge и «наша» прошивка, окно перезагрузки)
  tests/test_cli.py         + парсер reboot/ota/flash --via
  tests/test_nodes_rawcmd.py  + реестр с host, resolve_target/resolve_host
```

Тесты: **242** (`unittest` и `pytest`, железа нет). HTTP-двойник узла
(`tests/test_remote.py::MockNode`) эмулирует обе прошивки: save-and-reboot
`POST /api/settings`, `POST /api/system/reboot`, `POST /api/firmware`
(сверка загруженных байт, прогресс), окно «узел перезагружается» (соединения
рвутся), ошибки (500/404). Проверяется и отрицательный сценарий: узел
DroneBridge по HTTP честно отказывает в OTA с текстом ограничения.

---

## 4. План OTA для нашей прошивки узлов

Протокол (клиент уже реализован в `remote.py`/`httpapi.py`,
`remote.OTA_PROTOCOL_VERSION = 1`):

1. **Разметка**: `partitions.csv` с `otadata` + `ota_0`/`ota_1` (вместо
   `factory`); bootloader поддерживает выбор раздела автоматически.
2. **Сервер (прошивка)**:
   * `GET /api/system/info` → `{"firmware": "blimp", "version": "...",
     "capabilities": ["ota", "reboot"], ...}` — клиент определяет
     возможности по `capabilities`;
   * `POST /api/firmware` (`application/octet-stream`, `Content-Length`
     обязателен) → `esp_ota_begin` / `esp_ota_write` (чанки) / `esp_ota_end`,
     ответ `{"status": "success", "version": ...}`, затем `esp_restart()`;
   * `POST /api/system/reboot` → `{"status": "success"}` → `esp_restart()`;
   * `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` по MAVLink (serial) — перезагрузка
     без HTTP.
3. **Безопасность/откат**: на старте `esp_ota_mark_app_valid_cancel_rollback`;
   неудачный запуск → автоматический откат на предыдущий раздел; перед
   заливкой клиент сверяет magic/размер образа (уже делает — загрузка идёт
   одним файлом с Content-Length).
4. **Распространение по сети**: WiFi AP/STA — напрямую; ESP-NOW — перспектива:
   чанки через GND-узел (ретрансляция), в v1 — только WiFi.
5. **CLI/веб**: уже готовы (`fleet ota --via http`, прогресс по байтам,
   верификация «ушёл → вернулся» и версии до/после).

Для DroneBridge-узлов в нашей сети OTA планировать не нужно: они либо
прошиваются через serial-over-IP (§2.2), либо со временем заменяются нашей
прошивкой.

---

## 5. Ограничения и непроверенное на железе

**На железе НЕ проверялось** (железо отключено, всё покрыто юнит-тестами на
двойниках):

* реальная перезагрузка живого DroneBridge через `POST /api/settings`
  (поведение взято из исходников v2.4.1; проверено на HTTP-двойнике);
* реальная OTA-загрузка на живой узел (endpoint `/api/firmware` —
  спецификация нашей будущей прошивки, сервер пока не написан);
* реальная прошивка через `rfc2217://` (esptool v5.7.0 заявляет поддержку —
  loader.py/см. §2.2; код не гонялся против живого шлюза);
* поведение `esp_rfc2217_server` на стенде (входит в esptool, не запускался).

Прочие ограничения:

* **перезагрузка DroneBridge работает только в Wi-Fi режимах** (AP/STA): в
  ESP-NOW узел без IP, и ни HTTP, ни MAVLink перезагрузки у прошивки нет
  (§1.3–1.4) — для ESP-NOW узлов DroneBridge удалённая перезагрузка
  невозможна в принципе (пока узел не переведён во временную Wi-Fi-точку
  `provision --set esp32_mode=ap`, что тоже требует либо MAVLink PARAM_SET +
  внешний ребут, либо USB);
* перезагрузка неявная (перепост настроек): если прошивка начнёт сравнивать
  настройки и не перезагружаться при отсутствии изменений — `fleet reboot`
  сообщит «перезагрузка не наблюдалась» (уже обработано, verified=False);
* авто-транспорт (`--via auto`) у узла с host и портом сначала опрашивает
  HTTP (до 5 с); для «глухих» узлов это добавляет задержку — можно указать
  `--via serial`;
* `fleet ota` через serial-over-IP пишет и bootloader/partitions/www из
  релиза (не только app): это гарантирует согласованность образов, но
  требует стабильной сети на всё время прошивки; при обрыве — повторить
  команду (полностью безопасно, без erase);
* `esp_rfc2217_server` не имеет аутентификации (предупреждение в его
  `--help`): держать шлюз в закрытой сети/за firewall;
* HTTP API DroneBridge без авторизации (как в прошивке) — перезагрузка/смена
  настроек доступны всем, кто в той же сети;
* проверка версии после OTA (`version_before -> version_after`) полагается
  на поле `version` ответа `/api/system/info` — для DroneBridge покажет версию
  2.4.1, но HTTP OTA к DroneBridge и не применяется.
