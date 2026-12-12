# Сеть: blimpnet, ESP-узлы, fleet, дашборд

Топология связи флота, протокол blimpnet v0, прошивка и эксплуатация
ESP-узлов, инструменты `fleet` и дашборд. Первичные источники:
[p2p-network.md](../p2p-network.md) (спека протокола),
[software-plan.md](../../../backlog/software-plan.md) §2.1–2.2 (топология),
[firmware/esp/README.md](../../esp/README.md),
[firmware/tools/README.md](../../tools/README.md),
[backlog/fleet-tool.md](../../../backlog/fleet-tool.md),
[backlog/fleet-web.md](../../../backlog/fleet-web.md),
[backlog/fleet-ota.md](../../../backlog/fleet-ota.md).

## Топология (звезда, зафиксирована)

```
Борт ×N: FC —UART(blimpnet/MAVLink)— ESP-узел ──ESP-NOW──┐
Пульт TX12 ──ELRS 2.4 ГГц──> ELRS RX ──UART(CRSF)──> FC  │ (RC, приоритет)
                                                          ▼
                                       ESP-узел базы ──USB── RP5/ПК оператора
                                                          │
                                              дашборд (fleet web, браузер)
```

- Все устройства — узлы blimpnet с node id: `0x0000` база, `0x0001/0x0002` FC,
  `0x0010` ESP базы, `0x0011/0x0012` ESP бортов, `0x002x/0x003x` проксируемые
  (ELRS RX, UWB-метки) — таблица в [p2p-network.md](../p2p-network.md).
- RC (ELRS/CRSF) отделён от телеметрии: отказ Wi-Fi не отнимает ручное
  управление. Помехи 2.4 ГГц (ELRS + Wi-Fi + ESP-NOW) — см. риски
  [software-plan.md](../../../backlog/software-plan.md) §6.
- Каждый борт — свой SysID (`BLIMP_SYSID`), своя binding phrase ELRS; Model Match
  гарантирует управление одним аппаратом.

## blimpnet v0 (кратко)

Лёгкий P2P-протокол поверх любого транспорта (UART-поток, ESP-NOW ≤250/1470 Б,
UDP). Кадр: sync, ver/flags, src, dst, ttl, type, seq, len, payload ≤240,
crc16 (13 Б накладных). Flood+TTL с дедупликацией, ACK/повторы (3×500 мс),
фрагментация до 1024 Б. Типы: HELLO (0x01, discovery), PING/PONG, ACK,
CHANNEL_SWITCH, RPC_REQUEST/RESPONSE (удалённая консоль), TELEMETRY/COMMAND/
MISSION/LOG, FILE_START/CHUNK/END (OTA). Ограничения v0 осознанные: **без
аутентификации** (любой узел может выполнить RPC у соседа), seq после ребута —
случайный. Источник истины: [p2p-network.md](../p2p-network.md).

Реализации: C++ `firmware/src/core/net/` (header-only, один код в FC и ESP),
Python-зеркало `firmware/tools/blimpnet/` (байт-в-байт, golden-векторы обеих
стеков в `test_net_golden.cpp` / `test_golden.py`):

```bash
python3 -m tools.blimpnet listen --bind 0.0.0.0:14550          # из каталога firmware/
python3 -m tools.blimpnet send --to 127.0.0.1:14550 --node 1 --dst 2 --type 0x11 --hex deadbeef --need-ack
```

## ESP-узлы (своя прошивка, трек C3)

Прошивка узла — `firmware/esp/` (ESP-IDF): blimpnet-роутер (ESP-NOW ↔ UART),
HELLO-маяк (200 мс, потеря соседа ~0.41 с), консоль, NVS-конфиг, LED-статусы
(fault 10 Гц / alone 1 Гц / linked постоянно).

```bash
. $IDF_PATH/export.sh                  # ESP-IDF (на стенде: /home/daniyar/blimp-workspace/esp-idf)
cd firmware/esp && idf.py set-target esp32s3 && idf.py build
idf.py -p /dev/ttyACM0 flash monitor   # порт после usbipd attach
# консоль узла — из этого же каталога (firmware/esp):
python3 ../tools/esp_node.py -p /dev/ttyACM0 smoke 0x0012   # info→neighbors→ping→pong
# (из корня the_blimp: python3 firmware/tools/esp_node.py …)
```

Конфиг узла — NVS (namespace `blimp`): `id`, `role`, `chan`, `uart` → `save`
→ `reboot` в консоли. Ловушки (полный список — [esp/README.md](../../esp/README.md)):
sdkconfig липкий (`idf.py reconfigure`); консоль только UART0/USB — транспорт
всегда UART1; кадры >250 Б не пройдут через ESP-NOW v1 (v2 — до 1470 Б);
авто-каналы по умолчанию выключены. Установленный статус bring-up (rtt 3–5 мс
и т.д.) — [roadmap](../../../backlog/roadmap.md) трек C.

## fleet — управление сетью (CLI)

Единый инструмент (из каталога `firmware/`):

```bash
python3 tools/fleet doctor                       # usbipd/порты, живые/мёртвые, рекомендации
python3 tools/fleet discover --all               # чип/MAC/настройки NVS каждого узла
python3 tools/fleet flash <node|--all> [--provision]   # erase + write_flash; --provision — сразу настройки
python3 tools/fleet provision --all              # NVS-образ настроек без веб-морды (секрет из tools/logs/)
python3 tools/fleet monitor <node>               # трафик: MAVLink/CRSF, LQ/RSSI
python3 tools/fleet link-test --a P1 --b P2      # тест эфира туда-сюда, pass/fail
python3 tools/fleet ota <node> --fw <bin>        # OTA по сети (serial-over-IP / HTTP / blimpnet)
python3 tools/fleet reboot <node|--all>          # удалённая перезагрузка узла через его HTTP API (без USB)
python3 tools/fleet cmd <node> raw <текст>       # сырой вывод для отладки
python3 tools/fleet cmd <node> raw --hex <hex>   # данные как hex (БЕЗ --hex строка уходит как текст!)
python3 tools/fleet web                          # дашборд (см. ниже)
```

- Узлы именуются реестром `tools/fleet/nodes.csv` (колонки `name,port,busid,host`,
  образец — [nodes.example.csv](../../tools/fleet/nodes.example.csv)) либо
  прямо путём порта/адреса.
- **OTA через blimpnet** (по воздуху через шлюз-сосед):
  `python3 tools/fleet ota 0x0011 --via blimpnet --gateway <порт шлюза> --fw esp/build/blimp_node.bin`.
  ⚠️ Известный **незакрытый баг**: обратный путь (статусы цели) глохнет после
  ~2 КБ при send-wait — продолжить отладку по
  [handoff-blimp-2026-12-07](../handoffs/handoff-blimp-2026-12-07.md) §4;
  критерий C3 «узел прошивается по воздуху» пока не закрыт (см. roadmap).
- **Безопасность портов** (WSL2/usbipd): порты открываются только после
  изолированной проверки `probe_port` (защита от «зомби»-портов, D-state);
  правило не отключать (см. [fleet-tool.md](../../../backlog/fleet-tool.md) §1).
- Подключение новой точки одной командой:
  `python3 tools/fleet flash /dev/ttyACM3 --provision` (DroneBridge-сценарий) —
  [fleet-tool.md](../../../backlog/fleet-tool.md) §3.

## Дашборд (web)

```bash
python3 tools/fleet web                  # http://127.0.0.1:8080/ (порт: --port)
```

Экраны: дашборд узлов (flash/provision/monitor кнопками, живой лог работ),
форма NVS-настроек, монитор трафика (MAVLink-типы, LQ, телеметрия), link-test,
консоль (allowlist `discover|doctor|cmd`). Демо-режим удалён — только реальные
узлы. Веб-слой на stdlib, без внешних зависимостей; авторизации нет — только
локальное доверенное использование (127.0.0.1). Подробности API/экранов —
[fleet-web.md](../../../backlog/fleet-web.md).

## Статусы

Текущее состояние треков C/D (blimpnet на железе, OTA, база RP5, дашборд) —
**только** в [roadmap.md](../../../backlog/roadmap.md); здесь — процедуры.
