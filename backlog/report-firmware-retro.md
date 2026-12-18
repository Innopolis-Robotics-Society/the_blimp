# Разбор полётов: разработка прошивки FC от нуля до стенда + внешний ресерч

Дата: 2026-12-07. Материалы: `backlog/handoff-blimp-2026-12-03.md`, `firmware/docs/handoffs/handoff-blimp-usb-2026-12-04.md`, `firmware/docs/handoffs/handoff-blimp-fc-2026-12-06.md`, `firmware/docs/handoffs/handoff-blimp-2026-12-07.md`, `backlog/firmware-observability.md`, `backlog/research-boot-stm32f722.md`, `backlog/research-hardware-mamba.md`, `backlog/roadmap.md`, `firmware/docs/architecture.md`, `firmware/docs/adr/`, `git log --oneline --all`.
Внешние источники — только первоисточники (st.com, официальные репозитории/доки перечисленных проектов); каждое утверждение снабжено URL; неподтверждённое помечено **«не подтверждено»**.

---

## 1. Краткое резюме

1. **Критический путь «плата молчит» был не одной причиной, а цепочкой из трёх независимых дефектов**: инструмент прошивки не запускал приложение (`:leave` без загрузки), «грязный» Go-старт после ROM-DFU ломал перенастройку PLL в HAL (падение до USB), а телеметрия физически уходила на пины моторов (PA9/PA10 вместо PB6/PB7). Каждый по отдельности давал полную «тишину» — лечение по одному симптому не снимало остальные.
2. **Главная ловушка железа — «грязный» старт из ROM-загрузчика** (AN2606 Go/AN3156 leave): PLL остаётся источником SYSCLK, периферия не в reset-состоянии, висят USB-прерывания, VTOR «смотрит» на нашу флеш (на F722 нет программного remap!), IWDG настроен загрузчиком. Выход: гигиена старта (NVIC-маски, сброс USB-ядра, HSI→PLL, явный `VTOR`, `enable_irq` перед прыжком в ROM-DFU) + запись flash ТОЛЬКО через HAL.
3. **USB CDC умер на неочевидном свойстве HAL PCD**: `ep->maxpacket` для EP0 = 0, пока EP0 не открыт через `HAL_PCD_EP_Open` — любая передача обрезалась до ZLP («Device Descriptor Request Failed»). Фикс — две строки, найдено сверкой с эталонным ST USB Device Library.
4. **Observability окупился сильнее отладчиков**: язык светодиода (стадии старта), «карман диагностики» в flash (kind/стадия/PC/LR/USB-счётчики, читается через DFU), STATUSTEXT в телеметрию, `boot_test.sh --fault` с вердиктами. На стенде без SWD это единственный канал постмортем-анализа — и он сработал.
5. **Процесс «тесты до железа + golden-векторы + эталон для сверки» ускорил всё**: хостовые сьюты ядра (18), tools (319), сверка MAVLink-кадров с pymavlink и с живым дампом Betaflight с той же платы — источник пинов и доказательство вины UART.
6. **Внешний ресерч показывает, что наши боли универсальны**: у ArduPilot есть crash_dump.bin в flash при hard-fault + watchdog-рестарт (то, что у нас уже в зачатке), у PX4 — автоматизированный стендовый набор px4bench (reboot_loop/usb_replug/boot_health с «золотым» baseline), детерминированный replay логов, инъекция отказов в симе; у Renode — эмуляция STM32 с нашим же bootloader'ом без железа; у Crazyflie — супервизор падений и монитор частоты управляющего цикла.
7. **Ключевые незакрытые риски**: гипотеза H1 (option bytes BOOT_ADDx) так и не доказана/не опровергнута тестом с чистым сбросом; «долгая инициализация ESC» не разобрана; failsafe-политика (A7) должна опираться на проверенные чужие модели (двухфазный failsafe Betaflight, лестница действий PX4); RC от ELRS идёт ступенями ~5 Гц (замер ~196 мс) — сглаживание обязательно.

---

## 2. Разбор полётов

### 2.1 Таймлайн ключевых проблем

| Когда | Проблема | Корневая причина | Стоимость* | Итог |
|---|---|---|---|---|
| до 12-03 | Плата не подаёт признаков жизни после прошивки (LED тёмный, USB не перечисляется, телеметрии нет); Betaflight на той же плате работает | См. три строки ниже — это была **цепочка** | ~1–2 дня тупика | закрыто 12-03..12-04 |
| до 12-03 | Приложение «не стартовало вообще» | `tools/flash.sh` завершал прошивку `dfu-util -D /dev/null ... :leave` — нулевой DNLOAD не выполнял Go/leave, МК оставался в DFU. Все замеры «нет моргов» были сделаны на висящем загрузчике (`research-boot-stm32f722.md` §4.1) | часы | фикс: полноценная загрузка с `:leave`, опция `--stay` |
| до 12-03 | Прошивка падала до USB даже после правильного leave | «Грязный» Go-старт (AN2606): загрузчик оставил PLL источником SYSCLK → `HAL_RCC_OscConfig` отказывался перенастраивать PLL → `Error_Handler` | часы | фикс: переход на HSI перед перенастройкой |
| 12-03 | Телеметрия «исчезает», хотя радиоканал жив | Телеметрия шла на **пины моторов PA9/PA10** вместо UART1 **PB6/PB7** (доказано дампом конфигурации Betaflight с живой платы: `resource SERIAL_TX 1 B06` и т.д.); заодно DShot/ADC заглушки в `blimp_config.h` не соответствовали плате | часы | фикс конфига; источник пинов — Betaflight-таргет + дамп |
| 12-03..12-04 | USB CDC «Device Descriptor Request Failed» | В HAL PCD `ep->maxpacket` для EP0 = 0 до `HAL_PCD_EP_Open`; наша `UsbCdc::init()` открывала только EP1/EP2 → EP0-ответы обрезались до 0 байт (ZLP вместо дескриптора) | часы (поиск) | фикс: `HAL_PCD_EP_Open(0x00/0x80, 64, CTRL)`; сверено с ST `STM32_USB_Device_Library` |
| 12-03..12-04 | Прыжок в ROM-DFU умирал: «Unknown USB Device» | `jump_to_system_bootloader()` шёл с PRIMASK=1 и VTOR=0; на F722 **нет** программного remap (`SYSCFG_MEMRMP`) — нулевой адрес алиасил нашу флеш; USB-прерывания загрузчика уходили в нашу векторную таблицу | часы | фикс: NVIC-маски, часы в reset-состояние (HSI), `SCB->VTOR = 0x1FF00000`, `__enable_irq()` перед прыжком (AN3156 §5.5) |
| 12-04 | IMPRECISERR → HardFault при записи диагностики во flash | Сырые регистровые записи (KEYR/SR/CR + сторы в массив) стабильно падали на «грязных» стартах (после Go), на чистых сбросах работали | **часы** (прямо зафиксировано в handoff: «ловушка тратила часы — лечится одной заменой») | фикс: flash-запись только через `HAL_FLASH_Unlock/Ex_Erase/Program/Lock` |
| 12-04 | IWDG срабатывал ПОСРЕДИ старта (все карманы: «стадия 8») | Таймаут 5 с при -O0 (медленные busy-wait-морги + init + IRQ перечисления) не покрывал старт | часы | таймаут 10 с |
| 12-04 | Карман диагностики молчал/врал | kind-кодировка: магия занимала младший байт; диагностические слова после POR не обнулялись | часы | фикс формата (15 слов), naked-обработчики фолтов с PC+LR из кадра исключения |
| 12-06 | Моторы не крутятся на стенде (нули) | Матрица смесителя не настроена (`Mixer::set_matrix`) | часы | дефолт по геометрии sim |
| 12-06 | Путаница при пилотировании | Ось тяги задумана от НИЗА стика (0..1), старая модель «от центра» путала пользователя | часы | модель зафиксирована |
| 12-06 | Тяга «рваная» | RC из ELRS MAVLink-режима приходит ступенями ~5 Гц (замер: интервалы ~196 мс) | часы | сглаживание тяги (собрано; приёмка A5 открыта) |
| 12-06 | Скачки ESC «реконнект/перезагрузка» | Нестабильность DShot600 (питание 2S/мотор 0802 проверено — не оно) | часы | понижение до DShot300 (`BLIMP_DSHOT_RATE`) |
| 12-06 | Арминг-латч «отравлялся» периодическими failsafe Kill | Kill по RC-loss сыпал в латч арминга | часы | фикс `update_arming` + критерий RC-loss согласован с моделью «Kill = моторы стоп» (коммиты 919bce2, 8496c2b) |
| — | Образ перерос в сектор кармана диагностики и убивал прошивку | Переполнение flash-кармана линковкой (коммит 9a4c571) | часы | ограничение секций линкер-скрипта |
| — | Тайминг DShot был неверен в 1000 раз | Ошибка масштаба в bit timing (коммит c7361dc) | часы | фикс |
| сквозной | Стенд WSL2/usbipd: «зомби»-порты /dev/ttyACM*, D-state, отвалы attach | usbipd оставляет старые узлы после пере-перечисления; чтение из старого узла «в пустоту» | «массу времени» на протяжении всех сессий | процедуры: detach/attach перед циклом, цензус потока (>100 байт за ~5 с), `safeio.open_checked` |
| 12-07 (сеть) | OTA по blimpnet глохнет на обратном пути после ~9 обменов | **Не подтверждено**: подозрение на полудуплекс радио шлюза/его очередь TX при встречном трафике | открытый фронт | дамп обратного потока на границе шлюза (следующие шаги handoff 12-07) |

\* Стоимость — **оценка** по хронологии сессий и пометкам в handoff'ах (точные тайм-логи в материалах отсутствуют); «часы» = до дня, «дни» = многодневный тупик.

### 2.2 Ловушки (подробно)

1. **Go-старт / leave без сброса периферии.** AN2606: «When executing the Go command, the peripheral registers used by the bootloader are not initialized to their default reset values before jumping to the user application» — загрузчик оставил часы (PLL как источник SYSCLK, 60 МГц), GPIO, IWDG, SysTick. AN3156 §5.5: leave = нулевой DNLOAD + GETSTATUS, прыжок в `[addr+4]` **без системного сброса**, и «приложение должно сначала погасить висящие USB-прерывания и сбросить ядро, и только потом включать прерывания»; работает только при корректном VTOR. Источники: https://www.st.com/resource/en/application_note/an2606-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf , https://www.st.com/resource/en/application_note/an3156-how-to-use-the-usb-dfu-protocol-in-the-stm32-bootloader-stmicroelectronics.pdf . Следствия у нас: HSI→PLL перенастройка, NVIC-маски + сброс OTG, `VTOR=0x1FF00000` при прыжке в ROM, `__enable_irq()` перед прыжком.
2. **PLL/HAL на «грязном» старте.** `HAL_RCC_OscConfig` не перенастраивает уже «чужой» PLL — фикс перед переключением на HSI. Плюс «clock security system» загрузчика включён (отказ HSE = системный сброс, AN2606 Table 98).
3. **Flash только через HAL.** Сырые регистровые записи на «грязных» стартах давали IMPRECISERR→HardFault, на чистых работали — классическая «работает у меня»-ловушка. Лечение — одна замена на `HAL_FLASH_*`.
4. **EP0 maxpacket=0 в HAL PCD.** `HAL_PCD_Init` не открывает EP0; `USB_EPStartXfer` для EP0 IN делает `xfer_len = min(xfer_len, maxpacket)` → при 0 любая передача = ZLP. Две строки `HAL_PCD_EP_Open(0x00/0x80)` — как `USBD_LL_OpenEP` в эталонном ST-стеке.
5. **IWDG 10 с.** Загрузчик оставляет IWDG с максимальным прескалером (AN2606 Table 98); наш старт при -O0 укладывался в 5 с на грани — сторож срабатывал посреди инициализации. Диагноз: все карманы показывали одну и ту же «стадию 8».
6. **Телеметрия на пинах моторов.** PA9/PA10 на MAMBAF722_2022B — MOTOR4/MOTOR7, UART1 — PB6/PB7. Ловушка маскировалась тем, что `HAL_UART_Init` не проверяет пины и возвращает `HAL_OK` на любых. Практический урок: **доказательство — дамп конфигурации с живой платы** (Betaflight), а не чтение разводки «на глаз».
7. **MAVLink: порядок полей на проводе.** COMMAND_LONG сериализуется по размеру полей (`param1..7, command, target_system, target_component, confirmation`), не по порядку структуры C — команда DFU не работала, пока не попали в спеку.
8. **Телеметрия/RC-канал ELRS MAVLink ~5 Гц.** Замеренные интервалы ~196 мс → любая тяга из RC обязана сглаживаться; `RADIO_STATUS` почти не приходит → контроль линка по RSSI/LQ (задача A7).
9. **Стендовые:** «зомби»-порты ttyACM (живой — самый свежий узел; чтение старых = 0 байт без ошибки), DFU появляется через ~8–10 с, приложение через ~35–40 с, команда перезагрузки действует мгновенно (падение с шины — верный признак); `pkill -f` с литералом убивает собственный shell; sdkconfig ESP-IDF «липкий».
10. **Модельные ловушки стенда A5:** неустановленная матрица смесителя (нули), ось тяги от низа стика, Hold/UWB морозил тягу без моста (в ручном режиме UWB не требуется), отравленный арминг-латч периодическими Kill, DShot600 нестабилен на данном ESC (лечится DShot300).

### 2.3 Что сработало как процесс

**Доказано (по фактам в материалах):**
- **Язык светодиода**: `led_blink` по стадиям (конструктор → init → clock → pins → drivers), heartbeat 1 Гц, мигание LED0 в `Error_Handler`; blinky-веер пинов квадратной волной (доказал, что код исполняется).
- **Карман диагностики в flash** (`.noinit` + scratch-сектор): kind/сбросы/счётчик/стадия/CFSR/PC/LR (naked-обработчики фолтов), USB-счётчики (IRQ/SETUP/DataIn/DataOut/Reset/StallEP0 + снимки GINTSTS/GINTMSK); читается `boot_test.sh --fault` из DFU; вердикт печатается скриптом («IRQ=0 → NVIC/вектор/CLK48» и т.д.).
- **Отказоустойчивость инициализации**: нефатальные `init()` (лог + продолжение), телеметрия по доступным каналам — «никакой вечной тишины».
- **Тесты до железа**: хостовые сьюты ядра (18), golden-тесты MAVLink, сверенные с pymavlink и с C-стеком; tools — 319 тестов; CI (host/python/cross); симулятор (physics + property-тесты + SITL). Многие баги ловились до железа (10 кейсов `test_mavlink_cmd` и т.п.).
- **Эталон для сверки вместо гаданий**: дамп Betaflight с живой платы (пины!), ST USB Device Library (семантика EP0/SetAddress), побайтовая сверка кадра COMMAND_LONG.
- **Handoff-конвенция**: хронология, явный список «не искать заново», «гипотезы и их судьба», ловушки стенда, разделение «доказано/не подтверждено» в research-доках — следующая сессия не тратила время на повторный разведчик.
- **Процедуры без кнопок**: `flash.sh` (MAVLink-команда → ROM-DFU → прошивка с верификацией чтением → `:leave`) — вся цепочка управляемости одной командой.

**Гипотезы / не подтверждено (отделить от фактов!):**
- **H1 (option bytes BOOT_ADD0 переписан → всегда DFU)** — не подтверждена и не опровергнута: решающий тест (Betaflight → чистое переподключение без кнопок) из handoff 12-03 **не был выполнен**. Практически симптом исчез после фиксов flash.sh/Go-старта, но знаменатель option bytes никто не сверял (см. §5).
- **H2 (падение до конструкторов)** — не подтвердилась: после фиксов инструментов/старта прошивка живёт.
- **H3 (в blinky-векторнике нули → прыжок в 0 при «грязном» Go-старте с включёнными прерываниями)** — гипотеза для диагностической прошивки, не проверялась отдельно.
- **«Долгая инициализация ESC»** (наблюдение пользователя, handoff 12-06) — не разобрана.
- **OTA (blimpnet): полудуплекс радио шлюза как причина гибели обратного пути** — не подтверждено; проверенные исключения: не seq/дедуп, не данные, клиентский поток жив.
- **Отладочная проба «морг LED на каждый SETUP» не мигала** — причина не выяснена (вероятно, проба ломала тайминги ИРК или была не в том бинаре).
- Калибровка гиро (дрейф yaw ~0.5°/s) — известная мелочь, смещение не калибровалось.

---

## 3. Ресерч: первоисточники

### 3.1 Bring-up STM32F7 с нуля: типовые ловушки старта

У нас уже разобраны AN2606 (bootloader/Go), RM0431 (boot config/option bytes), AN3155/AN3156 (USART/DFU-протоколы). Новое:

1. **AN4661 «Getting started with STM32F7 Series MCU hardware development»** (Rev 5) — практическое руководство по «железной» части старта: power supply (в т.ч. независимое питание USB-трансивера), reset-цепь (POR/PDR/PVD, system reset), часы (HSE crystal/bypass, **CSS — clock security system**), **§4 Boot configuration** (таблица boot-режимов BOOT0+BOOT_ADD0/BOOT_ADD1, типовая схема подключения BOOT-пина с ~10 кОм подтяжкой, §4.3 System bootloader mode), debug-порт (SWJ), decoupling/PCB. Там же таблица периферии загрузчика: **DFU = USB OTG FS (PA11/PA12)**, USART1 = PA9/PA10 (обратите внимание: bootloader-UART1 — это «наши» пины моторов!), USART3, CAN, I2C, SPI. https://www.st.com/resource/en/application_note/an4661-getting-started-with-stm32f7-series-mcu-hardware-development-stmicroelectronics.pdf
2. **AN2867 «Guidelines for oscillator design on STM8AF/AL/S and STM32 MCUs/MPUs»** (Rev 25, 2026-10) — дизайн HSE-кварца (нагрузочные емкости, gain margin): прямая опора для «PLL не стартует / CSS ресетит»-класса проблем, которые мы касались (8 МГц HSE обязателен для DFU [AN2606 Table 98]). https://www.st.com/resource/en/application_note/an2867-oscillator-design-guide-for-stm8af-stm8al-stm8l-stm8s-stm32-mcus-stmicroelectronics.pdf
3. **AN4767 «On-the-fly firmware update for dual bank STM32 microcontrollers»** (X-CUBE-DBFU) — dual-bank live update, relocatable VTOR, code-in-RAM. Полезно как **концепция** для нашего OTA-трека; для F722 (одна банка — **не подтверждено**, проверить по RM0431/DS11556) механика напрямую не применима. https://www.st.com/resource/en/application_note/an4767-on-the-fly-firmware-update-for-dual-bank-stm32-microcontrollers-stmicroelectronics.pdf
4. Практическое подтверждение «правил гигиены Go-старта» — AN2606 §4.1 («регистры периферии, использованной загрузчиком, не приводятся к значениям сброса — приложение должно их переконфигурировать») и AN3156 §5.5 (VTOR, погасить висящие USB-прерывания, сбросить ядро до `enable_irq`) — уже в наших доках, здесь для полноты: https://www.st.com/resource/en/application_note/an2606-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf , https://www.st.com/resource/en/application_note/an3156-how-to-use-the-usb-dfu-protocol-in-the-stm32-bootloader-stmicroelectronics.pdf
5. **Renode — эмуляция STM32 с нашим же firmware/bootloader без железа** (через официальный док ArduPilot): Renode исполняет **немодифицированный** STM32-образ (`.elf/.apj`, включая bootloader платы и реальный ChibiOS/драйверный код, DMA и шины) на эмулированном MCU; описания плат генерируются из hwdef. «Reproduce and debug board-specific problems without owning the board». Полезно для отладки boot/DFU/оптион-байтов-сценариев. https://ardupilot.org/dev/docs/renode-emulation.html (сам renode.io из нашей сети недоступен — **содержимое renode.io не проверялось**).
6. STM32CubeProgrammer — инструмент чтения/записи option bytes (BOOT_ADDx/RDP/BOR_LEV) через DFU; задокументировано в UM2237: https://www.st.com/en/development-tools/stm32cubeprogrammer.html (сам UM2237 глубоко не разбирался).

### 3.2 Прошивки FC с нуля: архитектура, суперцикл vs RTOS, DShot, failsafe

**Betaflight** (суперцикл + приоритетный планировщик задач, без RTOS):
- Планировщик: задачи с `desiredPeriodUs` и приоритетами, `TASK_PRIORITY_REALTIME = -1` — «Task will be run outside the scheduler logic»; **PID-контур** (`TASK_PID = taskMainPidLoop`) идёт с периодом `TASK_GYROPID_DESIRED_PERIOD` (синхронизирован с гиро) с приоритетом REALTIME; `TASK_MAIN` 1000 Гц; `TASK_RX` 33 Гц с event-driven `rxUpdateCheck` и фолбэком на периодику. https://github.com/betaflight/betaflight/blob/master/src/main/fc/tasks.c , https://github.com/betaflight/betaflight/blob/master/src/main/scheduler/scheduler.h
- **Метрики детерминизма планировщика**: `DEBUG_SCHEDULER_DETERMINISM` + статистика опозданий задач (`lateCount`), jitter/σ периода гиро — тайминг-обсервабельность из коробки. https://github.com/betaflight/betaflight/blob/master/src/main/scheduler/scheduler.c
- **DShot**: два класса реализации — таймерный (`pwm_output_dshot*.c`) и bit-bang таймер+DMA (`dshot_bitbang*.c`); константы протокола: символ-рейты DShot150/300/600 (150/300/600 ксим/с), кадр 16 бит + 3 hold-состояния в конце («to allow ESC to sample the last bit correctly»); диапазон тяги 48..2047 (`DSHOT_MIN_THROTTLE`). https://github.com/betaflight/betaflight/blob/master/src/platform/common/stm32/dshot_bitbang_impl.h , https://github.com/betaflight/betaflight/blob/master/src/main/drivers/dshot.h
- **DShot telemetry**: бидир-декод GCR (`dshot_bitbang_decode.c`), типы телеметрии ESC (eRPM/темп/напряжение/ток/события) и **качество кадров — скользящее окно пакетной статистики** (`DSHOT_TELEMETRY_QUALITY_*`) — готовый образец счётчиков надёжности линка ESC. https://github.com/betaflight/betaflight/blob/master/src/main/drivers/dshot.h
- **Failsafe — двухфазная модель с таймингами**: фазы `IDLE → RX_LOSS_DETECTED → LANDING/LANDED → RX_LOSS_MONITORING → RX_LOSS_RECOVERED` (+ GPS_RESCUE/AUTOPILOT); guard time `failsafe_delay` (шаг 0.1 с), провал RX = 10 мс (`PERIOD_RXDATA_FAILURE`), восстановление требует ≥100 мс валидных данных (`PERIOD_RXDATA_RECOVERY`); процедуры: auto-landing / drop / GPS Rescue; переключатель failsafe: Stage1 / Kill / Stage2. https://github.com/betaflight/betaflight/blob/master/src/main/flight/failsafe.h
- **SITL**: `make TARGET=SITL`, физика в Gazebo, каналы `betaflight→gazebo udp://127.0.0.1:9002`, `gazebo→betaflight 9003`, UARTы поверх TCP `576x`, конфиг в `eeprom.bin`. https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/target/SITL/README.md
- **CI**: `make EXTRA_FLAGS=-Werror checks`, `make EXTRA_FLAGS=-Werror test-all` (все юнит-тесты) + CH32-регрессии. https://github.com/betaflight/betaflight/blob/master/.github/workflows/ci.yml

**PX4** (RTOS NuttX, uORB, work queues — контраст нашей суперцикл-модели):
- Тайминги/архитектура: модульная структура на uORB-топиках, SITL исполняет тот же flight code на хосте; «CI builds every NuttX target but never boots one» — признание, что SITL ≠ железо (см. 3.3). https://docs.px4.io/main/en/simulation/
- **DShot**: DShot150/300/600 («set to the highest speed supported by your ESC»), команды ESC через MAVLink-shell-модуль `dshot`, ESC-телеметрия (UART + EDT), **BDShot** (бидир по тому же проводу) — аппаратно поддержан на STM32H7/i.MXRT (**для F722 поддержка BDShot в PX4 не подтверждена**), ESC EEPROM AM32 читается/пишется из GCS; serial passthrough для конфигурации ESC bit-bang UART на F7/H7 (до 19200 бод). https://docs.px4.io/main/en/peripherals/dshot.html
- Полётные «test cards» — процедуры приёмки: **MC_08 DSHOT ESC Test**, **MC_04 Failsafe Testing**. https://docs.px4.io/main/en/test_cards/mc_08_dshot.html , https://docs.px4.io/main/en/test_cards/mc_04_failsafe_testing.html

**ArduPilot** (RTOS ChibiOS, сложный планировщик — контекст):
- SITL: FDM-физика получает выходы серво/моторов и возвращает «сенсоры»; `sim_vehicle.py` + MAVProxy; **JSON interface** — простой протокол для своего физического бэкенда (прямой аналог нашего SITL-подключения); внешние симуляторы (Gazebo/X-Plane/JSBSim/RealFlight). https://ardupilot.org/dev/docs/simulation-2.html
- Autotest: `Tools/autotest/autotest.py` — повторяемые сценарии в `sim_vehicle.py`, полный прогон vehicle-тестов ~40 мин, valgrind-логи, `--gdbserver`; запускается на autotest-сервере «on most changes». https://ardupilot.org/dev/docs/the-ardupilot-autotest-framework.html

**Crazyflie** (FreeRTOS, крошечный квадрокоптер — ближе всего к нашему «малому» профилю):
- Управляющий цикл стабилизации идёт с фиксированным периодом (`vTaskDelayUntil(..., F2T(RATE_MAIN_LOOP))`), а **отдельная задача-супервизор валидирует фактическую частоту цикла** (окно 1 с, допуск 997–1003) и печатает `WARNING: stabilizer loop rate is off`. https://github.com/bitcraze/crazyflie-firmware/blob/master/src/modules/src/stabilizer.c
- **Supervisor / crash handling**: состояние `crashed` включается только через `tumbled` (большой наклон долго / вверх ногами коротко) → действие по умолчанию — **срез тяги всех моторов** (свободное падение, чтобы не работали винты об стены); выход — явный запрос crash recovery по CRTP. https://github.com/bitcraze/crazyflie-firmware/blob/master/docs/functional-areas/supervisor/crash_handling.md
- Юнит-тесты и модульная структура sensor-to-control: https://github.com/bitcraze/crazyflie-firmware/blob/master/docs/development/unit_testing.md , https://github.com/bitcraze/crazyflie-firmware/blob/master/docs/functional-areas/sensor-to-control/index.md

**iNav / dRonin:**
- iNav — форк Cleanflight-наследия: собственный `src/main/scheduler/scheduler.c` существует (https://github.com/iNavFlight/inav/blob/master/src/main/scheduler/scheduler.c), ветка разработки `maintenance-10.x` (GitHub API). Глубокий разбор архитектуры не проводился — **детали не подтверждены**.
- dRonin (форк TauLabs-наследия): репозиторий https://github.com/d-ronin/dRonin — **не развивается с 2021-09** (последний push, GitHub API); как источник идей практически не актуален.

**Вывод для нас.** Суперцикл + приоритетный планировщик задач (Betaflight) — самая близкая к нашей архитектуре модель, и её паттерны нам прямо полезны: REALTIME-приоритет PID-цикла в такт гиро, event-driven задачи с периодическим фолбэком, метрики опозданий/джиттера цикла. RTOS-подходы (PX4/ArduPilot) дают не тайминги, а **модели failsafe, тестов и обсервабельности**.

### 3.3 Тестирование FC-прошивок: SITL/HIL, golden-векторы, ESC

1. **PX4 SITL**: lockstep симулятор↔PX4 («locked to run at the same speed... possible to pause the simulation to step through code»), ускорение `PX4_SIM_SPEED_FACTOR`, **SIH** — физика C++-модулем **внутри PX4**, умеет работать **на самом полётном контроллере** (`SYS_HITL=2`) — HIL-полёт без пропеллеров; Simulator MAVLink API: `HIL_SENSOR`, `HIL_ACTUATOR_CONTROLS`, **`HIL_STATE_QUATERNION`** («actual simulated position/attitude... can be logged and compared to PX4's estimates» — готовый паттерн «правда сима vs оценка». https://docs.px4.io/main/en/simulation/
2. **PX4 unit/functional tests**: GTest unit tests (минимальные зависимости), GTest functional tests (params/uORB), SITL unit tests (`tests all` / `tests jig` в pxh), `make tests TESTFILTER=<regex>`; пример closed-loop: **TECSControlClosedLoopTest** — «couples the TECS controller to a minimal aircraft model... perfect state knowledge and no model mismatch, so any tracking error comes from the controller itself» (паттерн замкнутого теста контроллера с CSV-логом кейсов). https://docs.px4.io/main/en/test_and_ci/unit_tests.html
3. **PX4 fuzz tests и sanitizers** — задокументированы как часть test&CI (страницы существуют): https://docs.px4.io/main/en/test_and_ci/fuzz_tests.html , https://docs.px4.io/main/en/test_and_ci/sanitizers.html
4. **PX4 «Simulate Failsafes»** — инъекция отказов в SITL: `failure gps off|stuck|wrong|ok` (gate `SYS_FAILURE_EN`), батарея (`SIM_BAT_MIN_PCT`/`SIM_BAT_DRAIN`), потеря RC/дата-линка (`NAV_RCL_ACT`/`NAV_DLL_ACT`), второй GPS с антенным смещением для проверки GNSS-редундантности. https://docs.px4.io/main/en/simulation/failsafes.html
5. **ArduPilot autotest** (см. 3.2) + **юнит-тесты на GTest** (`./waf tests`, гоняются на autotest-сервере на большинстве изменений): https://ardupilot.org/dev/docs/unit-tests.html
6. **Replay логов** (обе системы): PX4 «System-wide Replay» — детерминированный проигрыш залогированных сенсорных топиков через выбранные модули (например EKF2) с `orb_publisher.rules` (кто имеет право публиковать) и переопределением параметров (fixed/dynamic по таймстемпам); ArduPilot «Replay» — аналог (https://ardupilot.org/dev/docs/testing-with-replay.html — страница в навигации доков). https://docs.px4.io/main/en/debug/system_wide_replay.html
7. **Betaflight SITL/CI** — см. 3.2 (SITL+Gazebo; CI: checks + test-all + регрессии).
8. **ESC/DShot-тестирование**: PX4 test card MC_08 (DShot ESC Test) + CLI-модуль `dshot` (команды ESC); Betaflight — статистика качества DShot-телеметрии (скользящее окно). **Готовых «ESC-симуляторов»/DShot-тестеров в первоисточниках не найдено — не подтверждено.** Вариант с открытым ESC-прошивкой как референсом/донором железа: **AM32** (open-source ESC firmware; PX4 явно поддерживает AM32/EDT): https://github.com/AlkaMotors/AM32-MultiRotor-ESC-firmware
9. **Golden-векторы**: наша практика (сверка с pymavlink) совпадает с подходом «эталонная реализация как оракул»; у чужих проектов отдельной «golden vectors»-методологии в первоисточниках не нашёл — **не подтверждено** (кроме HIL_STATE_QUATERNION «truth»-сравнений PX4 и closed-loop тестов).

### 3.4 Observability в embedded: crash dumps, постмортем без SWD

1. **ArduPilot — watchdog + crash dump в flash (близкий аналог нашего кармана!)**: при HARD FAULT (нелегальная инструкция, выход за память...) watchdog-handler **до сброса** пишет `WDG` в бортовой лог и GCS и создаёт **`crash_dump.bin` в flash-области `@SYS`** — «contains the cpu state and registers for later analysis»; факт watchdog-сброса виден в логе (`WDOG`-сообщение с колонками Reset/...). https://ardupilot.org/copter/docs/common-watchdog.html
2. **PX4 — дамп hard fault в консоль + офлайн-декод**: на отказе печатаются регистры/стеки (IRQ/user stack, R0..R8, xPSR, EXC_RETURN, содержимое стека) — затем «load the exact binary into the debugger» (`arm-none-eabi-gdb build/.../px4_...elf`) и расшифровка адресов `info line *0x...`. Работает без отладчика на стенде (дамп через консоль). https://docs.px4.io/main/en/debug/gdb_hardfault.html
3. **ESP-IDF core dump** (наш ESP-мост!): panic handler сохраняет снапшоты всех задач (TCB+стек), формат **ELF**, контроль целостности **SHA-256**, приёмник — flash (отдельный раздел) или UART; декод `idf.py`; опция `CONFIG_ESP_COREDUMP_CAPTURE_DRAM` добавляет .bss/.data/heap; количество снапшотов задач ограничено `CONFIG_ESP_COREDUMP_MAX_TASKS_NUM`. https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-guides/core_dump.html
4. **Zephyr**: модуль coredump (`DEBUG_COREDUMP`) — регистры+память; бэкенды: **LOGGING, LOGGING_UDP, FLASH_PARTITION** (раздел flash!), NULL; уровни дампа памяти (MIN — только стек исключения; THREADS — стеки всех тредов; LINKER_RAM), **CRC-32 трейлер** целостности, скрипты `coredump_gdbserver.py`/`coredump_udp_receiver.py`; fatal error handling: `k_oops()/k_panic()`, `k_sys_fatal_error_handler()` не должен возвращаться (системный сброс), stack canary → `K_ERR_STACK_CHK_FAIL`. https://docs.zephyrproject.org/latest/services/debugging/coredump.html , https://docs.zephyrproject.org/latest/kernel/services/other/fatal.html
5. **Watchpoints/ITM/DWT-трассировка требуют SWD/JTAG-отладчика** — на стенде без отладчика применимы только программные методы (консоль/телеметрия, дампы в flash). Отдельного ST-app-note про ITM/трассу на F7, который можно было бы процитировать по первоисточнику, я не нашёл — **не подтверждено**. Штатно у нас задействован SWJ-DP (SWD) — см. AN4661 §5 Debug management.

**Синтез**: индустрия к трём приёмам — (а) дамп CPU-состояния в несбрасываемую память с контрольной суммой (наш карман/`crash_dump.bin`/flash-partition), (б) офлайн-декод дампа точным бинарником (gdb `info line`), (в) «тихие» отказы = таймауты и вердикты (px4bench: «a timeout is reported as a failure naming exactly what stalled»). Наш «карман + boot_test.sh --fault» уже соответствует (а); не хватает формальной контрольной суммы/версии формата и скрипта декодирования.

### 3.5 Надёжность: watchdog, деградация сенсоров, failsafe-архитектуры

1. **Watchdog-практики**: ArduPilot включает IWDG по умолчанию («reset and restarted if a peripheral or some piece of code takes too long to complete or hangs the CPU») и **сохраняет причину** через crash dump (см. 3.4.1). У нас: IWDG кормится, таймаут 10 с (на старте). Учтите: загрузчик STM32 ставит IWDG с максимальным прескалером [AN2606 Table 98] — таймаут после Go-старта непредсказуем, пока не переконфигурируете. https://ardupilot.org/copter/docs/common-watchdog.html
2. **Failsafe-модель PX4 (референс для A7)**: лестница действий по возрастанию серьёзности — Disabled → Warning → Hold → Return → Land → Disarm → Flight termination; при нескольких одновременных failsafe берётся **наиболее серьёзный**; перед действием — задержка `COM_FAIL_ACT_T` в Hold («gives the user time to notice and override»); таймауты источников: `COM_RC_LOSS_T` (RC), `COM_DL_LOSS_T` (GCS-линк), действия `NAV_RCL_ACT`/`NAV_DLL_ACT`; **исключения режимов** (`COM_RCL_EXCEPT` — в каких режимах потеря RC игнорируется); потеря позиции → эскалация Return → Land → Descend; circuit breaker на flight termination (`CBK_FLIGHTTERM`, по умолчанию отключён). https://docs.px4.io/main/en/config/safety.html
3. **Детектор отказов PX4**: триггеры по крену (`FD_TILT_ERROR`/`FD_TILT_ERROR_T`), по потере высоты (`FD_ALT_LOSS`), по мотору (сравнение тока ESC с ожидаемым для команды, `MOTFAIL_*`), **«моторы не крутятся после арминга»** (`COM_ARM_CHK_ESCS`, по RPM-телеметрии: 50–80% spool-up — вердикт, disarm; предупреждение: для DShot выставить `DSHOT_MIN` достаточно высоко, иначе здоровые моторы = 0 RPM → disarm). Внешняя ATS-система (парашют) — по стандарту **ASTM F3322-18**. https://docs.px4.io/main/en/config/safety.html
4. **Failsafe RC у ArduPilot**: триггер — условия длящиеся > `RC_FS_TIMEOUT` (по умолчанию 1 с) или принудительный низкий тросль; действия (RTL/Land/SmartRTL/Brake) с деградацией («If the GPS position is not usable, the copter will change to Land Mode instead»); важная семантика: **после восстановления связи аппарат ОСТАЁТСЯ в failsafe-режиме** (не возвращается сам в прежний режим). https://ardupilot.org/copter/docs/radio-failsafe.html
5. **Деградация сенсоров (EKF)**: PX4 — инвалидация позиции по таймауту последнего фьюжна `EKF2_NOAID_TOUT` и по порогу `COM_POS_FS_EPH`, GNSS-редундантность (расхождение двух приёмников `COM_GNSS_H_MAX`/`COM_GNSS_V_MAX`, детекция перепутанных антенн); ArduPilot — EKF failsafe встроен в radio/mode failsafe-логику (отдельная страница в доках Copter не локализована мной — **её URL не подтверждён**). https://docs.px4.io/main/en/config/safety.html
6. **Стандарты**: специального стандарта «failsafe-архитектура прошивки FC» в первоисточниках **не найдено — не подтверждено**. Фактические опоры: ASTM F3322-18 (внешняя триггер-система парашюта — упоминается PX4), объёмы геозоны по терминологии **SORA/EASA** (contingency/emergency geofence volumes — упоминается PX4). https://docs.px4.io/main/en/config/safety.html

---

## 4. Рекомендации: что взять на вооружение (приоритизированно)

### P0 — закрыть текущие риски (недели A5/A7)

1. **Догнать незакрытую гипотезу H1 (option bytes)** — один тест на железе (см. §5.1). Цена вопроса: минуты; риск: «плата всегда в DFU» может вернуться на чистом сбросе. Плюс вписать в runbook восстановление BOOT_ADD0=0x0080/BOOT_ADD1=0x0040 через STM32CubeProgrammer [RM0431 §3.4.1; AN2606 Pattern 8].
2. **Взять модель failsafe PX4+Betaflight как основу A7** (детали в 3.5.2/3.2): наша модель «RC-loss = Kill» остаётся, но добавить: (а) guard-time перед действием (PX4 `COM_FAIL_ACT_T`-идея: Hold с возможностью перехвата) и порог восстановления ≥100 мс валидных RC (Betaflight `PERIOD_RXDATA_RECOVERY`) — чтобы периодические Kill не «отравляли» арминг (с нашим багом 919bce2 это ровно та же проблема); (б) явную семантику «после восстановления не возвращаемся в прежний режим» (ArduPilot) — зафиксировать в спеке failsafe; (в) исключения режимов (`*-EXCEPT`-идея).
3. **Стендовый набор по образцу px4bench** (3.3/4 выше): `reboot_loop` (ловит «стартует один раз»), `usb_replug` (утечки перечисления), `boot_health`-snapshot (снимок: стадии старта, счётчики USB из кармана, частоты контуров) с режимом **baseline/golden-сравнения** между сборками и юнитами; таймаут на каждую операцию с именем того, что зависло; gate по идентичности прошивки (git hash в карман/телеметрию). Прямо закрывает приёмку A5 и F2. https://docs.px4.io/main/en/test_and_ci/bench_testing.html
4. **DShot: остаться на DShot300** для данного ESC (наш вывод подтверждается практикой «скорость по datasheet ESC», PX4), добавить счётчики качества кадров/телеметрии ESC (паттерн Betaflight `DSHOT_TELEMETRY_QUALITY_*`) в нашу телеметрию/карман. Разобрать «длинную инициализацию ESC» осциллографом (§5). https://docs.px4.io/main/en/peripherals/dshot.html
5. **Формализовать карман диагностики**: контрольная сумма (Zephyr CRC-32 трейлер) или SHA/версия формата (ESP-IDF), поле git-hash сборки; скрипт декода по образцу PX4 (`info line *addr` по точному бинарнику) вместо ручного чтения слов. https://docs.zephyrproject.org/latest/services/debugging/coredump.html , https://docs.px4.io/main/en/debug/gdb_hardfault.html

### P1 — инженерная база (следующий спринт)

6. **Метрики тайминга суперцикла** (задача A6 напрямую): min/max/σ периода цикла + счётчик опозданий в телеметрию — паттерны Betaflight `DEBUG_SCHEDULER_DETERMINISM`/`lateCount` и Crazyflie `rateSupervisor` (997–1003 допуск, WARNING при срыве). Это «health check» для будущего PID-контура.
7. **Replay логов для estimator** (трек F2/B5): формат лога = сенсорные топики + правда сима (паттерн `HIL_STATE_QUATERNION`), проигрыш через тот же estimator с переопределением параметров (PX4 system-wide replay / ArduPilot Replay). Позволяет «догонять» сим железом и наоборот. https://docs.px4.io/main/en/debug/system_wide_replay.html
8. **Renode для boot/DFU/драйверной отладки** (тема 1): немодифицированный образ + наш ROM-bootloader-путь на эмуляции F7 — сценарии «грязного» Go-старта/option bytes можно отлаживать без стойки. https://ardupilot.org/dev/docs/renode-emulation.html
9. **SITL-усиление**: lockstep-семантика сим↔ядро + `SPEED_FACTOR` (PX4), инъекция отказов командами (`failure gps off/stuck/wrong`, потеря RC, батарея) для сценариев A7 в симе (PX4 Simulate Failsafes); наш JSON-мост по образцу JSON interface ArduPilot. https://docs.px4.io/main/en/simulation/failsafes.html
10. **Watchdog + crash-dump-цикл**: сохранить IWDG на 10 с во время bring-up, но задокументировать его происхождение после Go (AN2606 Table 98); сценарий «watchdog reset → карман + WDG-сообщение в телеметрию» по образцу ArduPilot (3.4.1).

### P2 — рост качества (по мере приближения к полётам)

11. **Fuzz/sanitizer для парсеров** (MAVLink/CRSF/DShot-decode): страницы PX4 fuzz tests и sanitizers как ориентир CI-практики.
12. **Closed-loop тесты контроллера** в симе (паттерн TECSControlClosedLoopTest: контроллер + минимальная модель без расхождений → ошибка только от контроллера, CSV-лог кейсов) для A6.
13. **«Golden unit»-сравнение плат** при масштабировании флота (px4bench baseline: сравнение частот топиков/boot snapshot эталонного юнита с каждым новым).
14. **Полётные процедуры по test cards** (PX4 MC_04 Failsafe Testing / MC_08 DShot ESC Test как шаблоны чек-листов) + наша модель failsafe, проверяемая в симе до железа (B4).
15. **Стандарты**: держать в поле зрения ASTM F3322-18 (если будет парашют/ATS) и терминологию SORA для геозон; отдельного «FC failsafe стандарта» нет — своя спека failsafe = наш артефакт (A7), писать как testable-спеку.
16. **OTA-трек (C3)**: концепция AN4767 (двойная банка/live update) — оценить применимость на F722 (**банк-структура F722 не проверена — не подтверждено**); наш текущий путь (ROM-DFU по команде) уже надёжен, держать его как rollback.

---

## 5. Чек-лист экспериментов и проверок

### 5.1 На железе (приоритетные)

- [ ] **Тест чистого сброса (закрывает H1)**: прошить Betaflight через свой Configurator → переподключить USB БЕЗ кнопок → Betaflight стартует? Если нет — читать option bytes (STM32CubeProgrammer): `BOOT_ADD0`=0x0080, `BOOT_ADD1`=0x0040, `RDP`=0xAA; выставить/перезаписать, контрольное чтение, сброс [RM0431 §3.4.1; AN2606 Pattern 8].
- [ ] **Поведение `:leave`** (jump vs reset): осциллограф/логический анализатор на NRST при `flash.sh` — дёргается ли NRST (AN3156 §5.5, рис. 11 ветка «Need reset?»).
- [ ] **«Грязный» старт**: 10× прошивка через ROM-DFU (команда 246/param1=3) + старт после Go — нет HardFault в кармане, флеш-запись через HAL, USB CDC поднимается каждый раз.
- [ ] **IWDG/стартовые стадии**: замер времени старта на -O0/-O2 по `led_blink`-стадиям; убедиться, что 10 с с запасом; зафиксировать, что IWDG после Go требует переконфигурации.
- [ ] **DShot300 vs 600**: часовой прогон на стенде со счётчиками качества кадров (ввести по образцу Betaflight stats); DShot600 — с осциллографом (джиттер bit timing), повторить для фикса масштаба тайминга (баг c7361dc).
- [ ] **«Долгая инициализация ESC»**: осциллограф на сигнале DShot при подаче питания/арминге — что реально шлётся в момент «долгой инициализации».
- [ ] **RC-cadence ELRS**: гистограмма интервалов RC_CHANNELS_OVERRIDE (подтвердить ~196 мс), проверить сглаживание тяги на ступеньках; `RADIO_STATUS`/RSSI/LQ — есть ли вообще (задача A7).
- [ ] **Failsafe-сценарии (A5 приёмка)**: выключение пульта → моторы стоп за заданный guard time; включение → **без** самовозобновления арминга (латч чист); многократные провалы RC не «отравляют» арминг.
- [ ] **reboot_loop ×100** (px4bench-идея): цикл «команда → DFU → flash.sh → старт», после каждого — чтение кармана (`boot_test.sh --fault`), ноль необъяснённых сбросов.
- [ ] **usb_replug ×20**: переподключения USB без кнопок — CDC перечисляется каждый раз, «зомби»-порты не сбивают процедуру (цензус потока).
- [ ] **Инъекция HardFault** (bad pointer/деление на 0 в тестовой сборке) → карман содержит PC/LR/стадию → скрипт декода по точному бинарнику (паттерн PX4 gdb-hardfault).
- [ ] **Loop-rate meter**: min/max/σ периода суперцикла + счётчик опозданий — в телеметрию (STATUSTEXT/BLIMP_*), проверить при нагрузке USB-телеметрией.
- [ ] **Сим vs железо (B5)**: одинаковые ступеньки тяги «RC → моторы» в симе и на стенде (SERVO_OUTPUT_RAW), расхождение фиксировать.

### 5.2 Без железа / в симе

- [ ] Сценарии A7 в симе с инъекцией отказов (потеря RC, потеря UWB, батарея) — сначала property-тесты failsafe-модели, потом SITL-сценарий (B4).
- [ ] Closed-loop тест control (A6) по паттерну TECS-теста: контроллер + минимальная модель дирижабля, CSV-кейсы, критерий «ошибка только от контроллера».
- [ ] Replay-пайплайн (F2): лог стенда → проигрыш через estimator с переопределёнными параметрами → сравнение ATTITUDE/оценок.
- [ ] Renode: прогон стартового цикла/DFU-перехода на эмуляции (можно без платы) — проверить сценарии «грязного» старта.
- [ ] Fuzz-прогон парсеров MAVLink/CRSF (разорванные кадры, мусор) в CI; sanitizer-сборка хостовых тестов.

### 5.3 Проверки утверждений этого отчёта

- [ ] Банк-структура flash STM32F722RE (одна/две банки) — по RM0431/DS11556 (для решения по AN4767/OTA).
- [ ] Поддержка BDShot на STM32F7 (PX4 документирует только H7/i.MXRT — проверить в Betaflight/док ESC, нужно ли нам).
- [ ] Схема BOOT0-цепи Mamba F722 APP (подтяжка/кнопка) — по-прежнему «не подтверждено» (см. research-hardware-mamba.md §2.5).
- [ ] URL страницы ArduPilot «EKF failsafe» — локализовать в доках Copter (не найдена при ресерче).

---
«Исследование выполнено AI-агентом; перед использованием проверить пункты раздела 5»
