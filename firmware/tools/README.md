# Bench-обвязка: работа с реальным железом

Инструменты для стенда (полётник + припаянный ELRS-приёмник) — чтобы агент мог
сам собирать, заливать и проверять прошивку без рук.

## 0. Разовое: подключить USB-железо к WSL

Эта машина — WSL2, USB по умолчанию виден только Windows. Чтобы плата появилась
в `/dev/ttyACM*` внутри WSL, на **Windows** (PowerShell от администратора):

```powershell
winget install --exact dorssel.usbipd-win     # один раз
usbipd list                                  # найти плату (STM32 BOOTLOADER / Betaflight STM32 VCP)
usbipd bind --busid <X-Y>                    # один раз на устройство
usbipd attach --wsl --busid <X-Y>            # после каждого переподключения
```

После `attach` в WSL появляется `/dev/ttyACM0` (или `/dev/ttyUSB0` для USB-UART).

**Важно:** при каждом ребуте/перепрошивке FC usbipd-сессия отваливается —
переподключать: `./tools/attach_usb.sh` (или `usbipd.exe attach --wsl --busid <X-Y>`
самостоятельно). Скрипт покрывает оба устройства (FC 1-2, пульт 1-7).

Проверить:

```bash
python3 tools/bench.py ports
```

## 1. Определить, что на плате сейчас

```bash
python3 tools/bench.py identify
```

Вердикты: `DFU` (пустой/бутлоаддер — сразу заливаем нашу), `Betaflight`
(CLI отвечает — можно проверить приёмник его средствами), `MAVLink` (наша/чужая
прошивка говорит), `Тишина`.

## 2. Залить прошивку

```bash
sudo apt install dfu-util          # один раз (нужен пароль sudo)
cmake -B build-fw -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-arm-none-eabi.cmake
cmake --build build-fw             # -> build-fw/blimp_fc.bin
./tools/flash.sh
```

Вход в DFU: удерживать BOOT на плате при подключении USB. Когда появится наша
прошивка — вместо этого будет MAVLink-команда reboot-to-bootloader.

## 3. Отладка

```bash
python3 tools/bench.py listen /dev/ttyACM0 --s 5   # сырые байты / MAVLink / CRSF
```

Диагностика приёмника на Betaflight: `serialpassthrough` UART1 -> USB
(готовая команда: `python3 tools/bench.py rx-sniff`). Если на UART1 тишина —
проблема не в софте: проверить линк/пайку (см. чек-лист в tools/README).
После passthrough — перезагрузка платы (переткнуть USB).

## 4. Пульт (RadioMaster TX12) — `tools/radio.py`

Пульт по USB отдаёт CLI (прошивка пульта): `ls`, `read`, `readsd`, `set`,
`serialpassthrough`, `reboot`, `play`, `beep`. Инструмент:

```bash
python3 tools/radio.py attach              # переподключить USB к WSL (после каждого ребута!)
python3 tools/radio.py ls /                # SD-карта пульта
python3 tools/radio.py run <cli-команда>   # любая CLI-команда
python3 tools/radio.py shell               # интерактивная оболочка (стрелки/история)
python3 tools/radio.py reboot              # перезагрузка
python3 tools/radio.py sniff --s 5         # пассивный слушатель
python3 tools/radio.py raw                 # сырой мост терминал <-> порт
```

На SD: `/MODELS/*.yml` (конфиги моделей EdgeTX-формата),
`/SCRIPTS/TOOLS/elrsV3.lua` (ELRS Lua). Открытый вопрос: аргументы
`serialpassthrough <port type> <port number>` — мост к внутреннему ELRS-модулю.

## 5. Пульт с backpack (диагностика)

Backpack **не входит** в архитектуру полёта (ADR-0003), но на стенде пригоден как
дополнительный диагностический канал: backpack поднимает Wi-Fi AP
(`ExpressLRS TX Backpack XXXXXX`, пароль `expresslrs`) и шлёт MAVLink на UDP 14550.
Подключить можно позже для сквозной проверки «пульт → приёмник → FC».

## 6. Сеть ESP-точек — `tools/fleet/`

Единый инструмент управления сетью ESP32-S3 (DroneBridge for ESP32): одна
команда — состояние, прошивка, настройка, отладка узлов. Подробности и
результаты исследования DroneBridge — `../backlog/fleet-tool.md`.

```bash
python3 tools/fleet doctor                      # usbipd/порты, живые/мёртвые, рекомендации
python3 tools/fleet discover --all              # чип/MAC/настройки NVS каждого узла
python3 tools/fleet flash <node|--all>          # erase + write_flash (чип определяется сам)
python3 tools/fleet provision --all             # настройки без веб-морды (NVS-образ, секрет из tools/logs/espnow-secret.txt)
python3 tools/fleet monitor <node>              # трафик: MAVLink/CRSF, LQ/RSSI
python3 tools/fleet link-test --a P1 --b P2     # тест эфира туда-сюда, pass/fail
python3 tools/fleet cmd <node> raw <hex|текст>  # сырой вывод для отладки
python3 tools/fleet web                            # веб-интерфейс той же сети: дашборд/узел/монитор/линк-тест/консоль (../backlog/fleet-web.md)
```

Узлы именуются через реестр `tools/fleet/nodes.csv` (name,port,busid) либо
прямо путём порта. Тесты: `python3 -m unittest discover -s tools/fleet/tests`.
Порты открываются только после изолированной проверки (защита от зомби-портов
usbipd) — не отключайте это правило. DTR/RTS при открытии — оба ПОДНЯТЫ
(дефолт pyserial, см. `safeio.open_serial`): оба опущенных дёргают EN на
схеме автосброса наших ESP-плат и ресетят узел при каждом подключении.

## 7. Консоль ESP-узла blimpnet — `tools/esp_node.py`

Наша прошивка ESP-узлов (`../esp/`, замена DroneBridge): консоль узла по USB
(115200). Пока вне fleet — для bring-up и отладки.

```bash
python3 tools/esp_node.py ports                        # какие порты видно
python3 tools/esp_node.py -p /dev/ttyACM0 cmd info     # id/роль/канал/аптайм
python3 tools/esp_node.py -p /dev/ttyACM0 cmd neighbors  # соседи из HELLO
python3 tools/esp_node.py -p /dev/ttyACM0 smoke 0x0012  # info → neighbors → ping → pong
python3 tools/esp_node.py -p /dev/ttyACM0 monitor --s 10  # слушать вывод узла
```

## Техника безопасности стенда

- Моторы: на стенде без пропеллеров; в прошивке bench-режима арминг отключён.
- Питание: USB достаточно для логики; силовую цепь (АКБ/ESC) не подключать без нужды.
