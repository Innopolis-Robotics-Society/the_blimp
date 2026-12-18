# Handoff: прошивка полётного контроллера the_blimp — USB + IMU (сессия 2026-12-04)

## СТАТУС: USB CDC ✅ + удалённый DFU ✅ + IMU ICM42688P ✅ (проверено на железе)

Что подтверждено вживую на Mamba F722 APP:
1. чистый старт → CDC **«Blimp FC»** (`0483:5740`) + MAVLink-телеметрия;
2. команда `COMMAND_LONG (246, param1=3)` → ROM DFU перечисляется автоматически;
3. `tools/flash.sh` → VERIFY → `:leave` → приложение стартует само (в т.ч. после Go);
4. **IMU ICM42688-P (SPI1) работает**: ATTITUDE в телеметрии, roll/pitch ≈ 0
   на статике (акселерокоррекция), yaw — дрейф чистого гиро (компаса нет);
5. стабильность: без перезагрузок, IWDG кормится; хостовые тесты 16/16.

## Главные уроки железа (НЕ ПОВТОРЯТЬ ОШИБКИ)

1. **Флеш-запись ТОЛЬКО через HAL** (`HAL_FLASH_Unlock/Ex_Erase/Program/Lock`):
   сырые регистровые записи (KEYR/SR/CR + сторы в массив) на «грязных» стартах
   (Go из ROM-загрузчика) стабильно давали IMPRECISERR -> HardFault; на чистых
   сбросах те же записи работали. Ловушка тратила часы — лечится одной заменой.
2. **Гигиена Go-старта** (AN3156 §5.5): NVIC-маски + сброс USB-ядра первым
   делом в `board::init()` (загрузчик оставляет висящие прерывания и живое USB).
3. **Сторожевой таймер: таймаут 10 с** (было 5): старт при -O0 (медленные
   busy-wait-морги + init + IRQ перечисления) укладывался в 5 с на грани —
   IWDG срабатывал ПОСРЕДИ старта (все карманы: «стадия 8»).
4. **Карман диагностики**: формат 15 слов (kind/сбросы/счётчик/стадия/CFSR…/
   USB-счётчики GINTSTS/GINTMSK/PC/LR); kind-кодировка починена (магия не
   должна занимать младший байт!); после POR диагностические слова обнуляются.
   Fault-обработчики naked: захватывают PC+LR из кадра исключения.
5. «Зомби»-порты /dev/ttyACM*: живой — самый свежий узел (ls -l).

## Задача

Довести прошивку `the_blimp/firmware` до работоспособного состояния на плате **Mamba F722 APP (MAMBAF722_2022B, STM32F722RET6)**. Предыдущие handoff: `../../backlog/handoff-blimp-2026-12-03.md` (контекст, стенд, ограничения) и часть 1 этого файла (история отладки старта/USB).

**Текущее состояние:** КОРНЕВАЯ ПРИЧИНА падения перечисления USB **найдена и исправлена в коде** (см. ниже). Прошивка собирается (`build-fw/blimp_fc.bin`, 54 КБ), хостовые тесты 16/16. **Осталось: прошить и проверить на железе** (шаги ниже).

## Правила (из the_blimp/firmware/AGENTS.md)

- НЕ использовать легаси: `the_blimp_swp`, `the_blimp_capstone`, `/home/daniyar/blimp-workspace/legacy/ardupilot`, `blimp_build`.
- Сборка: `cmake -B build-fw && cmake --build build-fw`. Тесты — `ctest --test-dir build` (хостовый harness `tests/test_framework.hpp`).
- C++20, `-fno-exceptions -fno-rtti`, без динамической памяти в контурах.
- Отвечать пользователю по-русски. НЕ уходить в циклы — двигаться к закрытию вопроса, минимум повторных проб.

## Стенд (WSL2 + usbipd)

- FC на шине Windows — busid **1-2**. Подключение: `usbipd.exe attach --wsl --busid 1-2` (от имени пользователя, не root).
- `usbipd.exe list` — состояние. После пересоздания USB-устройства аттач слетает, статус может стать `Not shared` — тогда нужен `usbipd.exe bind --busid 1-2` от **администратора Windows**.
- CH343-адаптеры `1a86:55d3` висят на `/dev/ttyACM0/1` — НЕ путать с платой (у платы VID `0483`).
- dfu-util: `/home/daniyar/blimp-workspace/dfu-util/extracted/usr/bin/dfu-util`; при нехватке прав — `wsl.exe -u root ...`.
- Прошивка: `./tools/flash.sh build-fw/blimp_fc.bin [--stay]`; диагностика: `./tools/boot_test.sh [--fault|--ob]`.

## КОРНЕВЫЕ ПРИЧИНЫ (обе исправлены)

### 1. «Device Descriptor Request Failed»: EP0 не открывалась через HAL_PCD_EP_Open

В HAL PCD поле `ep->maxpacket` для EP0 выставляется ТОЛЬКО в `HAL_PCD_EP_Open` (в `HAL_PCD_Init` оно = 0). Наша `UsbCdc::init()` открывала только EP1/EP2. Дальше `USB_EPStartXfer` (`stm32f7xx_ll_usb.c`) для EP0 IN делает `if (xfer_len > maxpacket) xfer_len = maxpacket` → при `maxpacket == 0` **любая** передача данных по EP0 обрезалась до 0 байт: устройство отвечало ZLP вместо дескриптора → «Device Descriptor Request Failed».

**Фикс** (`src/drivers/usb_cdc_stm32.cpp`, `UsbCdc::init()`, после `HAL_PCD_Init`):
```cpp
HAL_PCD_EP_Open(&hpcd_, 0x00, kEp0Mps, EP_TYPE_CTRL);
HAL_PCD_EP_Open(&hpcd_, 0x80, kEp0Mps, EP_TYPE_CTRL);
```
Это то, что эталонный ST-стек делает через `USBD_LL_OpenEP(0x00/0x80, CTRL, 64)` — сверено с рабочим референсом (ST `STM32_USB_Device_Library`, копия в `/home/daniyar/blimp-workspace/edgetx-build/edgetx/radio/src/thirdparty/STM32_USB_Device_Library`).

### 2. «Попытка уйти в DFU»: прыжок в ROM-загрузчик умирал на прерываниях

`jump_to_system_bootloader()` прыгал с **PRIMASK=1** (запрещённые прерывания) и **VTOR=0**, когда нулевой адрес после старта из флеша алиасит НАШУ флеш (у F722, в отличие от F4, НЕТ программного remap `SYSCFG_MEMRMP.MEM_MODE`!). Прерывания USB загрузчика либо маскировались, либо уходили в нашу векторную таблицу → ROM-DFU поднимал pull-up, но не отвечал на control-запросы: стабильный «Unknown USB Device» после аварийного ухода.

**Фикс** (`board_mamba_f722_app.cpp`): маскировать/снять NVIC-прерывания; часы к состоянию сброса (HSI, PLL/HSE off — AN2606 §4.1); **`SCB->VTOR = kSysMemBase` (0x1FF00000)**; **`__enable_irq()` перед прыжком**.

### Гипотезы из части 1 — их судьба:
1. **STATUS OUT EP0 не принимается — НЕ подтвердилась**: в коде уже есть `HAL_PCD_EP_Receive(0x00, nullptr, 0)` после DATA IN и обработка `on_data_out` для статуса; HAL для EP0 OUT программирует `XFRSIZ=64, PKTCNT=1` даже для нулевого приёма — армится корректно.
2. **SET_ADDRESS раньше времени — НЕ лечить**: референсный ST-стек (`usbd_ctlreq.c: USBD_SetAddress`) делает `HAL_PCD_SetAddress` ДО `USBD_CtlSendStatus` — т.е. наш «ранний» SetAddress совпадает с работающим эталоном. Оставлено как есть.
3. **Клок USB — проверен по коду**: PLLQ=9 при VCO=432 МГц → ровно 48 МГц; `__HAL_RCC_CLK48_CONFIG(RCC_CLK48SOURCE_PLL)` пишет `DCKCFGR2.CK48MSEL=0` = PLL(PLLQ) — сверено с `stm32f7xx_hal_rcc_ex.h` (`RCC_CLK48SOURCE_PLL == 0`). Менять не потребовалось.

**Остаточная неясность (не блокер):** отладочная проба «морг LED на каждый SETUP» в прошлой сессии не мигала. С учётом найденного бага SETUP-прерывания ДОЛЖНЫ были приходить (падение было уже на ответе) — вероятно, проба сама ломала тайминги (блокирующий `led_blink` ~0.6 с в контексте прерывания) или была не в том бинаре. Если перечисление НЕ поднимется и после фикса — смотреть USB-диагностику ниже: она однозначно скажет, приходили ли IRQ/SETUP.

## USB-диагностика (НОВОЕ: счётчики в scratch-секторе)

Если перечисление всё же не поднимется — `./tools/boot_test.sh --fault` теперь показывает счётчики USB прошлого запуска (слова [8..12] кармана, `board::g_usb_diag`, `.noinit`):

- `[8]` магия `0x55534201`; `[9]` байты: IRQ / SETUP / DataIn / DataOut (насыщающиеся до 255); `[10]` байты: Reset(ENUMDNE) / StallEP0;
- `[11]` последний `GINTSTS` на входе в `OTG_FS_IRQHandler`, `[12]` `GINTMSK`.

Вердикт печатается прямо скриптом:
- `IRQ=0` — прерывания OTG_FS не приходили (NVIC/вектор/CLK48);
- `IRQ>0, SETUP=0` — IRQ есть, SETUP не принимались;
- `SETUP>0, DataIn=0` — SETUP приняты, но ответы не уходили (EP0/FIFO);
- `SETUP>0, DataIn>0` — EP0 отвечал, копаться в DataOut/SET_CONFIGURATION.

Счётчики обнуляются в `UsbCdc::init()` (свежая сессия), копия в flash уезжает при следующем старте (`scratch_write`, формат теперь 52 байта / 13 слов).

## Что сделано в этой сессии (код изменён, НЕ закоммичено)

1. `src/drivers/usb_cdc_stm32.cpp`: открытие EP0 (`HAL_PCD_EP_Open` 0x00/0x80) — **главный фикс**; счётчики диагностики (`diag_bump`) в `on_setup`/`on_data_in`/`on_data_out`/`on_reset`/`ep0_stall`/`blimp_usb_irq`.
2. `src/board/board.hpp`, `board_mamba_f722_app.cpp`: `g_usb_diag[5]` в `.noinit`; `scratch_write` — 13 слов (добавлены [8..12]).
3. `tools/boot_test.sh --fault`: читает 64 байта, расшифровывает USB-счётчики с вердиктом.

Всё было в рабочем дереве и раньше (не закоммичено): маркеры `diag_stage`, LED active-low, сброс OTG перед стартом, FIFO EP2-notif и пр. — см. `git diff`.

## Следующие шаги

1. **Коммит** (код + tools + документация): фиксы EP0/DFU-jump, USB-диагностика в кармане, boot_test.sh.
2. Опционально: почистить маркеры `diag_stage` (сейчас держим — это observability), прогнать `code-review`.
3. После стабилизации: OTA-обновление (backlog), параметры/RC (research-доки).

## Важный урок: формат MAVLink-команд на проводе

Поля COMMAND_LONG на проводе упорядочены ПО РАЗМЕРУ (спека MAVLink):
`param1..7 (7×f32), command (u16), target_system, target_component, confirmation`.
Не паковать в порядке структуры C! Пример рабочей команды в DFU — см. обкатанный скрипт ниже:
```python
pl = struct.pack('<7fHBBB', 3.0, 0, 0, 0, 0, 0, 0, 246, 1, 1, 0)
frame = mavframes.build_frame_v2(76, pl, seq=11, sysid=255, compid=1)
```
(`tools/fleet/mavframes.py` — сборка кадров без pymavlink.)

## Ловушка стенда: «зомби»-порты /dev/ttyACM*

После каждого пере-перечисления usbipd оставляет старые узлы /dev/ttyACM*.
Живой порт — САМЫЙ СВЕЖИЙ по времени (`ls -l /dev/ttyACM*`), чтение из
старых даёт 0 байт без ошибок. Перед чтением делать `usbipd detach` +
`attach` и брать свежий узел.

## Полезные файлы

- `the_blimp/firmware/src/drivers/usb_cdc_stm32.cpp` — EP0-машина + (новое) открытие EP0 и счётчики диагностики.
- `the_blimp/firmware/src/board/board_mamba_f722_app.cpp` — LED, диагностика, scratch-flash (теперь 13 слов), аварийный DFU.
- `the_blimp/firmware/tools/boot_test.sh` — вердикты + USB-диагностика из кармана.
- Референс ST-стека (рабочий, для сверки): `/home/daniyar/blimp-workspace/edgetx-build/edgetx/radio/src/thirdparty/STM32_USB_Device_Library` + `targets/common/arm/stm32/usbd_conf.c`; HAL — `the_blimp/firmware/third_party/STM32CubeF7`.
- `the_blimp/backlog/research-boot-stm32f722.md`, `research-hardware-mamba.md` — память/старт/оптион-байты.

## Suggested skills

- `diagnosing-bugs` — если после фикса перечисление не поднимется (гипотеза → проба → замер, данные уже есть в `--fault`).
- `code-review` — перед финальным коммитом изменений прошивки.
- `tdd` — если потребуются хостовые тесты EP0-логики (без HAL).
