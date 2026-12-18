# Отчёт: управляемость и наблюдаемость прошивки FC (firmware observability)

Дата: 2025-12-03 · Статус: реализовано, проверено сборкой/тестами; проверка на
стенде — по команде из §5 (без физического вмешательства).

Плата: Mamba F722 APP (Betaflight-таргет **MAMBAF722_2022B**, STM32F722RET6).
Прошивка: `firmware/` (суперцикл + STM32 HAL + SITL-ядро).

---

## 1. Почему прошивка молчала

### 1.1 Первопричина — ДОКАЗАНА: телеметрия уходила не на те пины

Радиолинк был настроен на **USART1, пины PA9/PA10** (`src/blimp_config.h`,
секция «UART: радиолинк ELRS» — TODO-заглушки). По факту на этой плате:

| Назначение | Было в прошивке | На самом деле (MAMBAF722_2022B) | Источник |
|---|---|---|---|
| UART1 TX (к приёмнику) | PA9 | **PB6** | Betaflight `configs/DIAT/MAMBAF722_2022B/config.h`: `UART1_TX_PIN PB6` |
| UART1 RX (от приёмника) | PA10 | **PB7** | там же: `UART1_RX_PIN PB7` |
| PA9 | «UART TX» | **MOTOR4** | `MOTOR4_PIN PA9`; дамп с платы: `resource MOTOR 4 A09` |
| PA10 | «UART RX» | **MOTOR7** | `MOTOR7_PIN PA10`; дамп с платы: `resource MOTOR 7 A10` |

Приёмник ELRS припаян к «первому UART» платы — и это подтверждено **дампом
конфигурации Betaflight с этой же платы** (`tools/logs/betaflight_backup.txt`):

```
board_name MAMBAF722_2022B
serial 0 64 ...            # UART1, функция 64 = RX_SERIAL (приёмник)
resource SERIAL_TX 1 B06   # UART1 TX = PB6
resource SERIAL_RX 1 B07   # UART1 RX = PB7
```

Следствие: прошивка *исправно* слала HEARTBEAT/SYS_STATUS... на пины
моторов PA9/PA10. ELRS-приёмник на PB6/PB7 не получал ни байта → модуль не
во что конвертировать → ни Battery, ни FlightMode в CRSF. Ровно то, что
наблюдалось: радиоканал жив (телеметрия CRSF-канала идёт), телеметрии FC нет.

**Исправление:** `BLIMP_RADIO_UART_TX/RX = PB6/PB7` (AF7 = USART1); заодно
исправлены секции CRSF-варианта. Источник распиновки — Betaflight (разрешённый
в постановке надёжный источник), сверен с дампом с железа.

### 1.2 Гипотезы из постановки — проверены, не подтвердились как первопричина

- **«`radio_uart.init()` падает → вечный Error_Handler»** — не могло быть
  первопричиной: `HAL_UART_Init` не проверяет пины и на любых пинах возвращает
  `HAL_OK`. Фактически до `Error_Handler` прошивка не доходила — она крутила
  суперцикл, просто мимо приёмника. *Однако* сам паттерн был реальной угрозой
  (любой сбой драйвера = вечная тишина) — устранён, см. §3.
- **«`system_clock_config` — заглушка на HSI»** — устаревшая информация:
  в коде полноценный PLL от HSE (8 МГц → 216 МГц, over-drive, latency = 7 WS,
  PLLQ = 9 → ровно 48 МГц для USB). Кварц 8 МГц подтверждён: Betaflight
  `Makefile: HSE_VALUE ?= 8000000` (для F7 не переопределяется,
  у MAMBAF722_2022B своего нет).
- **Расхождение HSE_VALUE (25 МГц из шаблона HAL) и реального кварца** —
  гипотетически давало бы неверный бод UART (делитель BRR считается от
  `HSE_VALUE`) и/или вечный `Error_Handler` при незапускающемся PLL. Проверено:
  `src/board/stm32f7xx_hal_conf.h` определяет `HSE_VALUE = BLIMP_HSE_HZ = 8 МГц`
  до всех HAL-включений — расхождения нет, боды корректны.

### 1.3 Вторичные дефекты распиновки (заодно исправлены)

Заглушки в `blimp_config.h` расходились с платой и в других секциях
(приводили бы к «тихим» багам при появлении драйверов):

- **DShot**: были PB0/PB1/PB4/PB5 (на плате это MOTOR5/6/8 и SPI3_SDO!) →
  исправлено на MOTOR1–4: PC8/PC9/PA8/PA9 (по Betaflight).
- **ADC батареи**: был ADC1_IN1 → ADC3_IN11 (PC1, `ADC_VBAT_PIN`, `ADC_INSTANCE ADC3`).
- IMU SPI1 PA4–PA7 совпадал с Betaflight (`GYRO_1_*`) — без изменений.

---

## 2. Что сделано

### 2.1 USB CDC (Virtual COM Port) — канал наблюдаемости №1

- Новый драйвер `src/drivers/usb_cdc_stm32.{hpp,cpp}`: собственный минимальный
  USB Device стек (CDC ACM 1.1) поверх HAL PCD (`stm32f7xx_hal_pcd.c`,
  `stm32f7xx_ll_usb.c` — добавлены в сборку). Без динамической памяти.
  Дескрипторы: device/config/string (серийник — из UID МК); EP0 control +
  bulk IN/OUT (данные) + interrupt IN (уведомления ACM); control-запросы
  CDC: SET/GET_LINE_CODING, SET_CONTROL_LINE_STATE, SEND_BREAK.
- VID/PID `0483:5740` (ST VCP) — Linux `cdc_acm`/Windows `usbser` подхватывают
  по классу без драйверов; строка продукта — **«Blimp FC»**.
- Канал полностью равноправен радио: тот же MAVLink-поток (телеметрия +
  STATUSTEXT-диагностика + команды) — можно подключить QGC/Mission Planner к
  COM-порту или смотреть поток любым монитором.
- Такты/пины: PLLQ = 48 МГц (уже было), PA11/PA12 AF10 (`board/`), OTG FS
  clock + NVIC в драйвере, `OTG_FS_IRQHandler` в `stm32f7xx_it.c`.
- Реализация EP0 — по семантике ST USB Device Library (кусковая передача по
  64 байта, статус-стадии), сверена с исходниками стека и с поведением
  HAL-драйвера PCD в slave-режиме (DMA для OTG FS HAL выключает сам).

### 2.2 Удалённый вход в DFU (без кнопок)

- Команда: стандартная **`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` (246)** с
  `param1=3` — «reboot and stay in the bootloader until upgraded» (семантика
  параметров из спеки MAVLink, enum в нашем диалекте). `param1=1` — обычный
  перезапуск; `param1=2` (shutdown) — `MAV_RESULT_DENIED`. На любую команду
  уходит `COMMAND_ACK` (приоритетно, до периодики).
- Механика (`src/board/board_mamba_f722_app.cpp`): команда → магия в RAM-секции
  `.noinit` (переживает сброс; два слова с инверсией — от случайного совпадения)
  → `NVIC_SystemReset()` → `board::init()` первым делом видит магию, чистит её
  и прыгает в ROM-bootloader STM32 (MSP/вектор из системной памяти `0x1FF00000`,
  AN2606) → на шине появляется ST DFU (`0483:df11`) → `dfu-util`.
  Пауза `BLIMP_REBOOT_ACK_DELAY_MS` (250 мс) перед сбросом — успеть выслать
  `COMMAND_ACK` и осушить TX-буферы.
- Срабатывает по **обоим** каналам: USB CDC и радио ELRS.
- `tools/flash.sh` переработан: ищет наш CDC-порт (VID/PID/строка «Blimp FC»),
  шлёт кадр MAVLink1 `COMMAND_LONG` (сборка кадра вручную, CRC_EXTRA = 152;
  побайтово сверена с выводом нашего же C-стека — совпадает) → ждёт DFU →
  прошивка. Ветка Betaflight `'bl'` сохранена как запасная.

### 2.3 Отказоустойчивость (больше никакой вечной тишины)

- `main.cpp`: инициализация драйверов **не фатальна** — `radio_uart.init()` /
  `usb_cdc.init()` при ошибке логируются (`STATUSTEXT`, severity ERROR) и
  прошивка продолжает работать; остальной контур жив, телеметрия идёт по
  доступным каналам.
- `Error_Handler` остался только на действительно фатальных случаях
  (тактирование — без часов ничего не работает), но теперь **мигает LED0
  (PC15)** — зависание видно визуально, без осциллографа.
- Стартовые статусы (`blimp_fc: start`, `radio uart: ok/FAIL`, `usb cdc: ok/FAIL`)
  уходят в оба канала — диагностика сразу после старта.

### 2.4 Телеметрия с флагами ошибок

- `SYS_STATUS`: новые поля `sensors_present/enabled/health` (биты
  `MAV_SYS_STATUS_SENSOR_*`): RC_RECEIVER — здоров, пока радио инициализирован
  и приходят RC; VISION_POSITION — по `uwb_valid` оценщика. Видно и в CRSF
  (конвертация ELRS), и в GCS.
- `HEARTBEAT`/`SYS_STATUS`/`LOCAL_POSITION_NED`/`BLIMP_UWB_STATUS` — как раньше,
  рейт-планировщик + flow control по `RADIO_STATUS.txbuf` сохранены; теперь
  телеметрия уходит и в радио, и в USB CDC одним кадром.
- Новое в `link`: очередь `STATUSTEXT` (4 сообщения по 50 байт, без дин.
  памяти, при переполнении новое отбрасывается) и `COMMAND_ACK` — оба с
  приоритетом над периодикой.

---

## 3. Изменённые файлы

| Файл | Что |
|---|---|
| `src/blimp_config.h` | радиолинк PB6/PB7 (UART1, доказано), секция USB CDC (VID/PID/пины), `BLIMP_REBOOT_ACK_DELAY_MS`, исправлены DShot/ADC заглушки |
| `src/board/board_mamba_f722_app.cpp` | `reboot()/reboot_to_bootloader()` + `.noinit`-магия + прыжок в ROM-DFU (AN2606); USB-пины PA11/PA12 AF10; LED-индикация в `Error_Handler` |
| `src/board/board.hpp` | API перезагрузки/DFU |
| `src/board/stm32f722_flash.ld` | секция `.noinit (NOLOAD)` (магия переживает сброс) |
| `src/board/stm32f7xx_hal_conf.h` | `HAL_PCD_MODULE_ENABLED` (+include) |
| `src/board/stm32f7xx_it.c` | `OTG_FS_IRQHandler` → `blimp_usb_irq()` |
| `src/drivers/usb_cdc_stm32.{hpp,cpp}` | **новый**: USB CDC ACM (Virtual COM Port) |
| `src/core/mavlink/link.{hpp,cpp}` | события `Reboot`/`RebootBootloader`, `COMMAND_ACK`, очередь `STATUSTEXT`, `sensors_*` в `SYS_STATUS` |
| `src/main.cpp` | нефатальная инициализация, оба канала (UART+USB) на вход/выход, отложенная перезагрузка/DFU, флаги здоровья |
| `cmake/firmware.cmake` | USB CDC + HAL PCD/LL_USB в прошивке (вне списка задачи — необходимая склейка сборки) |
| `tests/test_mavlink_cmd.cpp` + 1 строка `tests/CMakeLists.txt` | **новый**: 10 хост-тестов команд/диагностики |
| `tools/flash.sh` | ветка «наша прошивка»: MAVLink → DFU → прошивка |

Не тронуто: `sim/`, `tools/fleet/`, ядро mixer/estimator/control/failsafe
(критических багов не обнаружено; `rc_ok` в main теперь `false` до первого
RC_CHANNELS_OVERRIDE — семантика входа failsafe, не его код).

## 4. Автоматическая проверка

```bash
cmake -B build && cmake --build build && ctest --test-dir build --output-on-failure
```

- **9/9 тестов зелёные**, включая новый `test_mavlink_cmd` (10 кейсов):
  reboot/DFU-события по param1 {0,1,2,3}, адресация на чужой SysID — игнор,
  приоритет `COMMAND_ACK` над периодикой, UNSUPPORTED на прочие команды,
  разорванный поток (кадр по 3 байта), `STATUSTEXT` (содержимое/очередь/
  переполнение), биты `SYS_STATUS`.

```bash
cmake -B build-fw -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-arm-none-eabi.cmake && cmake --build build-fw
```

- **Чисто** (warnings только стандартные newlib-заглушки `nosys`, были и до
  правок), `build-fw/blimp_fc.bin` генерируется (≈51 КБ).

Дополнительно (одноразовые проверки, не в репозитории): кадр `COMMAND_LONG`
из `tools/flash.sh` побайтово сверен с выводом сгенерированного C-стека
(совпадает) и прогнан через реальный `Link` — `Event::RebootBootloader` +
`COMMAND_ACK` на выходе.

## 5. Проверка на стенде — одна команда

```bash
./tools/flash.sh
```

Ожидаемый вывод (полный цикл без единой кнопки): `MAVLink reboot-to-bootloader
отправлен в /dev/ttyACM0` → `DFU найден, прошиваю ...` → `OK: прошито`.
Это одной командой доказывает всю цепочку управляемости: USB CDC жив →
команда дошла → прошивка сама ушла в ROM-DFU → прошилась.

Признак наблюдаемости телеметрии: после старта на экране пульта появляются
кадры **Battery/FlightMode** (конвертация ELRS MAVLink→CRSF), а на PC —
COM-порт `Blimp FC` с MAVLink-потоком (`HEARTBEAT`/`SYS_STATUS`, стартовые
`STATUSTEXT`).

## 6. Ограничения / открытые вопросы

- **USB-диагностика в scratch-секторе** (слова [8..12] кармана, `board::g_usb_diag`):
  счётчики IRQ/SETUP/DataIn/DataOut/Reset/StallEP0 + снимки GINTSTS/GINTMSK;
  читается `tools/boot_test.sh --fault` вместе с аварийным следом. Сбрасываются
  в `UsbCdc::init()` — карман показывает профиль именно прошлого запуска.
- **Проверка USB CDC и DFU на живом железе ещё не выполнялась** (работа шла
  без физического доступа): логика покрыта тестами, стек сверен с
  эталонной семантикой ST, сборка чистая; живой прогон — по §5.
- USB FIFO: RX 128 слов + TX 32/48/16 (896 Б) — вписывается в 1.25 КБ RAM
  OTG_FS; при живом прогоне с хостом-«нагрузкой» следить за `tx_dropped()`.
- `COMMAND_ACK` отправляется один (новый COMMAND_LONG затирает неотправленный) —
  для наших сценариев достаточно.
- Серийный номер USB — из UID МК (8 hex), уникален в пределах партии МК.
- DShot/IMU/ADC — починены только конфиги (пины/инстансы); драйверы — задачи
  этапов по `../backlog/software-plan.md`.
