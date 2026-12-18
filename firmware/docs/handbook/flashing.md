# Прошивка FC и диагностика

Заливка прошивки полётного контроллера (Mamba F722 APP), удалённый DFU,
диагностика аварий. Первичные источники:
[firmware/tools/README.md](../../tools/README.md),
[handoff-blimp-usb-2026-12-04](../handoffs/handoff-blimp-usb-2026-12-04.md),
[handoff-blimp-fc-2026-12-06](../handoffs/handoff-blimp-fc-2026-12-06.md),
[handoff-blimp-2026-12-07](../handoffs/handoff-blimp-2026-12-07.md).

## Подключение USB к WSL (стенд — WSL2)

USB по умолчанию виден только Windows. На Windows (PowerShell от администратора,
один раз): `winget install --exact dorssel.usbipd-win`; далее после **каждого**
переподключения/ребута железа:

```bash
./firmware/tools/attach_usb.sh        # покрывает FC и пульт; или usbipd.exe attach --wsl --busid X-Y
python3 firmware/tools/bench.py ports # проверить, что порты видны
```

FC на шине Windows — busid **1-2** (у платы VID `0483`; CH343-адаптеры
`1a86:55d3` — это НЕ плата). При `Not shared` нужен `usbipd.exe bind --busid 1-2`
от администратора Windows.

## Заливка: `tools/flash.sh`

```bash
./firmware/scripts/fetch_hal.sh        # если HAL ещё не скачан (см. build.md)
cmake -S firmware -B firmware/build-fw -DCMAKE_TOOLCHAIN_FILE="$PWD/firmware/cmake/toolchain-arm-none-eabi.cmake"
cmake --build firmware/build-fw        # -> firmware/build-fw/blimp_fc.bin
./firmware/tools/flash.sh              # дефолт: firmware/build-fw/blimp_fc.bin; свой образ — аргументом
```

Сценарий скрипта (одна команда, с верификацией чтением — байт в байт):
1. плата в DFU (`0483:df11`) — сразу заливка;
2. работает Betaflight — автоматически шлётся `bl` (bootloader), плата уходит в DFU;
3. иначе — подсказка войти в DFU кнопкой BOOT при подключении USB.

Опция `--stay` — прошить и оставить плату в DFU (без запуска приложения) —
нужна для `boot_test.sh`. После заливки `:leave` стартует приложение само.

**Удалённый DFU (без кнопок)**: из работающей прошивки команда MAVLink
`COMMAND_LONG` (246, param1=3) → ROM-bootloader → тот же `flash.sh`; работает
и после Go-старта. Кадр собирается `firmware/tools/fleet/mavframes.py::
build_frame_v2`; **порядок полей на проводе: param1..7, потом
command/target/confirmation** (упаковка по размеру полей, не по порядку
структуры!) — рабочий пример в
[handoff-blimp-usb](../handoffs/handoff-blimp-usb-2026-12-04.md), урок.

Прошивка ESP-узлов — в [network.md](network.md).

## Диагностика: `boot_test.sh`, карман диагностики

```bash
./firmware/tools/boot_test.sh          # вердикт «что делает плата при ЧИСТОМ сбросе»
./firmware/tools/boot_test.sh --fault  # расшифровка аварийного кармана прошлого запуска
./firmware/tools/boot_test.sh --ob     # попытка прочитать option bytes BOOT_ADD0/1 (из DFU)
```

- Вердикты: `MSP`/`CDC` (старт нормальный), `DFU` (чистый старт уходит в
  ROM-загрузчик — option bytes), `SILENT` (ни DFU, ни CDC за таймаут:
  BOOT_ADD0 в «пустоту» (option bytes) **или** падение приложения на старте).
- **Карман диагностики** (термин [GLOSSARY](../../../GLOSSARY.md)): слова в
  flash-секторе 0x08060000 (scratch), переживают сброс: причина аварии
  (kind: HARDFAULT/IWDG/…), стадия старта, PC/LR из кадра исключения,
  CFSR/HFSR/BFAR, USB-счётчики (IRQ/SETUP/DataIn/… — вердикт печатает скрипт).
- Живая наблюдаемость: `STATUSTEXT` (`ARMED`/`DISARMED`/`RC: link OK`/`RC: LINK LOST`),
  `SERVO_OUTPUT_RAW` (реальная тяга DShot), `RC_CHANNELS` (эхо ручек),
  `ATTITUDE` (ориентация). Слушать: `python3 firmware/tools/bench.py listen /dev/ttyACM0 --s 5`
  (сырые байты / MAVLink / CRSF), `identify` — что прошито (DFU / Betaflight / MAVLink / тишина).

## Ловушки старта и стенда (НЕ повторять)

1. **Флеш-запись — только через HAL** (`HAL_FLASH_*`): сырые регистровые записи
   на «грязных» стартах стабильно давали IMPRECISERR → HardFault.
2. **Гигиена Go-старта** (запуск из ROM-загрузчика без аппаратного сброса):
   NVIC-маски + сброс USB-ядра первым делом, часы на HSI (`clocks_to_hsi`) —
   загрузчик оставляет висящие прерывания и живое USB (AN3156 §5.5, AN2606 §4.1).
3. **IWDG — таймаут 10 с** (не 5): при -O0 старт укладывался в 5 с на грани,
   сторожевой срабатывал посреди старта.
4. **Прыжок в ROM-DFU**: снять NVIC, часы к состоянию сброса, `VTOR =
   0x1FF00000`, `__enable_irq()` перед прыжком (у F722 нет программного remap!).
5. **«Зомби»-порты `/dev/ttyACM*`**: после каждого пере-перечисления usbipd
   накапливаются мёртвые узлы (пишут в пустоту / вешают процесс в D-state).
   Живой порт — самый свежий (`ls -l`) или цензусом потока (>100 байт телеметрии
   за ~5 с); открывать только через проверку (`tools/fleet/safeio`, probe в
   подпроцессе). DTR/RTS при открытии — **оба ПОДНЯТЫ** (оба опущенных ресетят
   ESP-платы по схеме автосброса).
6. **DFU**: `dfu-util` на стенде — от root (`wsl.exe -u root`); DFU появляется
   через ~8–10 с после команды, приложение — через ~35–40 с (конструктор ~5 с).
7. **DShot600** на стенде давал «скачки ESC/перезагрузку» — лечится DShot300
   (`BLIMP_DSHOT_RATE`). RC в ELRS MAVLink-режиме приходит ступенями ~5 Гц —
   сглаживание тяги обязательно (`BLIMP_THROTTLE_SMOOTH_MS`).

Все уроки стендовых сессий — в [handoffs](../handoffs/): USB/DFU/IMU
(2026-12-04), DShot-стенд (2026-12-06), старт/карман (2026-12-03/07).

## Техника безопасности

- Моторы: на стенде **без пропеллеров** до приёмки безопасности; в bench-режиме
  арминг отключён.
- Силовую цепь (АКБ/ESC) не подключать без нужды; USB достаточно для логики.
