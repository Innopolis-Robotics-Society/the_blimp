# ESP-узел blimpnet (трек C3)

Своя прошивка ESP-узлов (замена DroneBridge): **blimpnet-роутер** поверх
ESP-NOW и UART. Ядро протокола — общий `../src/core/net/` (тот же код, что в
прошивке FC и хост-тестах). Спецификация: `../docs/p2p-network.md`.

## Что делает прошивка

- **Роутер flood+TTL** (`net_router.hpp`): форвардинг между интерфейсами
  (ESP-NOW ↔ UART), дедуп, ACK/повторы, фрагментация — всё из ядра.
- **ESP-NOW**: кадр blimpnet = payload ESP-NOW-пакета, flood broadcast'ом.
- **UART к FC**: байтовый поток кадров (FC — узел 0x0001/0x0002).
- **HELLO-маяк** (`net_node.hpp`): раз в 200 мс (`BLIMP_HELLO_PERIOD_MS`),
  таблица соседей; потеря соседа ≤ 400 мс (`BLIMP_NEIGHBOR_TIMEOUT_MS`);
  авто-PONG на PING.
- **Консоль** (USB/UART0): `info`, `stats`, `neighbors`, `ping <id>`,
  `echo <id> <text>`, `led`, `scan`/`chan` (каналы), `ask <id> <команда>`
  (полный контроль соседа по эфиру), provision (`id`/`role`/`chan`/`uart` →
  `save` в NVS).
- **LED состояния** (`main/led_status.hpp`): fault — мигает 10 Гц (радио не
  поднялось); alone — heartbeat 1 Гц (соседей нет); linked — горит постоянно
  (есть соседи из HELLO). GPIO и полярность — Kconfig (`BLIMP_LED_GPIO`,
  `BLIMP_LED_ACTIVE_LOW`); состояние видно в консоли: `info` → `led=`.

## Сборка и прошивка

```bash
. $IDF_PATH/export.sh                  # IDF: /home/daniyar/blimp-workspace/esp-idf
cd firmware/esp
idf.py set-target esp32s3              # или esp32
idf.py build
idf.py -p /dev/ttyACM0 flash monitor   # порт после usbipd attach
```

Прошивка из готового бинаря: `esptool.py -p PORT write_flash 0x0
build/blimp_node.bin` (или `idf.py` без монитора).

## Конфигурация узла

Дефолты — `main/Kconfig.projbuild` (menuconfig: "Blimpnet node"). Фактический
конфиг — NVS, namespace `blimp` (ключи: `node_id` u16, `role` u8, `channel` u8,
`uart_en` u8, `uart_tx`/`uart_rx`/`uart_baud`). Меняется через консоль:

```
> id 0x0011
> role air
> chan 6
> save
> reboot
```

Адресация узлов — `../docs/p2p-network.md`: 0x0010 ESP базы, 0x0011/0x0012 ESP
бортов. Роль: 0 = ground/база, 1 = air/борт.

## Стенд: проверка связи двух узлов

1. Прошить два узла (например, оба ESP32-S3), дать им разные `id`
   (`id 0x0011` + `save` + `reboot`, `id 0x0012` + ...).
2. На обоих `neighbors` — должен появиться сосед (HELLO каждые 200 мс).
3. `ping 0x0012` — ответ `pong ← 0x0012, rtt N мс`.
4. `echo 0x0012 hello` — узел 0x0012 пишет `rx: type=0x7E ...`.

## Статус и план

- [x] Ядро blimpnet (кадр, flood, ACK, фрагментация, golden-тесты) — общее
- [x] Прошивка узла: ESP-NOW + UART, HELLO/PING, консоль, NVS
- [x] Bring-up на железе (2026-12-03): 2×ESP32-S3, HELLO/соседи, PING/PONG
  (rtt 3–5 мс), ECHO-доставка; ESP-NOW v2 подтверждён (кадры до 1470 Б)
- [ ] Интеграция с `tools/fleet` (provision NVS-образом, link-test)
- [ ] UART-мост FC ↔ ESP (приём MAVLink от FC, телеметрия наружу)
- [ ] UWB-мост (UART-вход NLink → blimpnet), OTA-приём (`fleet ota`)
- [ ] Шифрование ESP-NOW (broadcast не шифруется — решение в v1)

## Практические заметки

- **Кадры > 250 Б**: ESP-NOW v1 несёт ≤ 250 Б payload, v2 — до 1470 Б
  (агрегация vendor-элементов; версия — свойство Wi-Fi-бинаря, транспорт
  узнаёт её в init и логирует). blimpnet-кадр максимум 253 Б: в v2 проходит
  целиком, в v1 полноразмерные кадры (253 Б, напр. не-последние фрагменты
  send_long) не пройдут — транспорт их отсчитает в tx_fail. Если bring-up
  покажет v1 — решать: IDF c v2 или ужимать кадры.
- **Консоль — только через драйвер UART**: регистровый VFS-драйвер TX крутится
  в busy-poll и при потоке вывода душит CPU (task watchdog). Эхо мусора
  запрещено; бинарные строки молча отбрасываются (инструменты вроде дашборда
  шлют MAVLink-бинарь в консоль).
- **Авто-каналы** (`chan auto`) по умолчанию ВЫКЛЮЧЕНЫ (не мешают);
  включаются командой `chan auto on` — сеть сама выбирает тихий канал и
  переключается синхронно, одиночка ищет сеть.
- **Прокси-узлы** (ELRS RX, UWB-метки, база RP5 без нашей прошивки) в
  дашборде не видны: цепь строится по HELLO-таблицам blimpnet, а прокси
  сами не шлют HELLO. Появятся, когда их адаптеры (FC, база) заговорят на
  blimpnet и начнут анонсировать прокси — см. p2p-network.md.
- **Потеря соседа**: протухание — `BLIMP_NEIGHBOR_TIMEOUT_MS` (400 мс),
  период HELLO должен быть заметно меньше (200 мс). Замер на стенде:
  потеря соседа после выключения узла — ~0.41 с.
- **seq после ребута** стартует случайно (`NetConfig::seq_start`, на железе
  `esp_random()`): иначе новые кадры совпадают со старыми `(src, seq)` в
  дедуп-кеше соседей и отбрасываются как дубликаты.
- **sdkconfig липкий**: смена `default` в Kconfig не обновляет уже
  сгенерированные значения — править sdkconfig или `idf.py reconfigure`.
- **Канал ESP-NOW** — один на всех; ELRS 2.4 ГГц соседствует по duty cycle
  (см. `backlog/research-esp32-repeater.md`). Канал меняем через NVS.
- **Пины UART**: дефолт TX=17/RX=18 — на ESP32-S3 DevKitC проверить, что это
  не USB-JTAG (GPIO19/20) и не пины флеша (35+).
- **UART0 (консоль)** не занимать под транспорт: транспорт всегда UART1,
  консоль — UART0/USB-Serial-JTAG.
