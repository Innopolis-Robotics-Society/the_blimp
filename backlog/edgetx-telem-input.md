# Отчёт: приём данных по USB-VCP в режиме Telemetry Mirror (полный дуплекс для GCS)

**Дата:** 2026-11-30
**База:** EdgeTX v2.12.6 (тег `v2.12.6`, commit `d218bfef`) + патч предыдущей задачи `edgetx-cli-fix.patch` (НЕ тронут, проверено побайтово), семейство `taranis`, `PCB=X7`, `PCBREV=TX12MK2`, FLAVOUR `tx12mk2`, MCU STM32F407xE
**Версия в прошивке:** `EdgeTX (2.12.6-cli-fix1-telem-input1)`
**Результат:** `edgetx-tx12mk2-telem-input.bin` + патчи `edgetx-telem-input.patch` (только эта задача) и `edgetx-tx12mk2-full.patch` (оба фикса целиком, vs v2.12.6) — все файлы в `/home/daniyar/blimp-workspace/edgetx-build/`

---

## 0. TL;DR

Было: режим `UART_MODE_TELEMETRY_MIRROR` («Telemetry Mirror») зеркалировал телеметрию **только наружу** — в `radio/src/serial.cpp` подключён лишь `telemetrySetMirrorCb(ctx, sendByte)`, приём не подключён (в соседнем case `UART_MODE_TELEMETRY` — прямой TODO «do we really need telemetry input over USB VCP?»).

Стало: **ввод работает и для того же режима**. Байты, которые хост пишет в COM-порт пульта (USB-VCP, режим Telemetry Mirror), складываются в FIFO из USB-ISR и из mixer-задачи небольшими порциями уходят в UART радиомодуля (направление radio → module) через DMA-`sendBuffer`. Тот же код обслуживает AUX-serial как источник (поллинг `getByte`), если настроить его в режим Telemetry Mirror. Дропы считаются, ничего не блокируется, существующие режимы (вывод зеркала, CLI, trainer, GPS) не тронуты.

**Важно (см. раздел 7):** наш патч гарантирует доставку байтов до UART модуля. Станут ли они «командами вверх по радиолинку» — зависит от прошивки ELRS-модуля: по исходникам стокового ELRS 3.5.0–4.1.0 сырые байты с UART пульта в uplink **не пробрасываются** (там принимаются CRSF-кадры; сырые MAVLink-байты модуль берёт только с собственного USB/backpack). Это надо проверить на железе (раздел 6, тест 2).

---

## 1. Контекст и root cause

Пульт RadioMaster TX12 MK2 + внутренний ELRS-модуль (CRSF, `INTMODULE_USART = USART1`, PB6/PB7). Телеметрия модуля зеркалируется на USB-VCP («Telemetry Mirror») — работает. Канал односторонний.

Root cause односторонности — **не дефект, а нереализованный ввод** (доказано кодом v2.12.6):

```c
// radio/src/serial.cpp (v2.12.6 + cli-fix), serialSetCallBacks()
  case UART_MODE_TELEMETRY_MIRROR:
    telemetrySetMirrorCb(ctx, sendByte);   // <-- только ВЫВОД (module -> host)
    break;

  case UART_MODE_TELEMETRY:
    // telemetrySetGetByte(ctx, getByte);
    // TODO: setRxCb (see MODE_LUA)
    //       de we really need telemetry
    //       input over USB VCP?            // <-- прямой TODO про ввод
    break;
```

Ни один колбэк приёма для mirror-режима не регистрируется: у USB-VCP-драйвера `getByte = nullptr`, а `setReceiveCb` для mirror не вызывается — байты из USB уходят в мусор (`VCP_Receive_FS` зовёт `receiveDataCb`, который для mirror не установлен).

Приём по USB уже реализован в `UART_MODE_LUA` (паттерн `luaSetGetSerialByte / luaAllocRxFifo / luaReceiveData / setRxCb`, `radio/src/lua/api_general.cpp`) — задача повторить его для mirror, без Lua.

---

## 2. Как устроен приём/передача: USB-VCP vs UART модуля (доказано кодом)

### 2.1 Источник: USB-VCP (COM-порт пульта)

- Драйвер `usbSerialDriver` (`radio/src/targets/common/arm/stm32/usbd_cdc.cpp`): `getByte = nullptr`, `setReceiveCb = usbSerialSetReceiveDataCb`, `sendBuffer = nullptr`, TX — кольцо 2 КБ (`usbSerialPutc`, с фиксом #8148 из задачи 1).
- RX-путь: `CDC_Receive_FS` → `VCP_Receive_FS()` → `receiveDataCb(Buf, Len)` — **из USB-ISR**. Значит, приёмный колбэк обязан быть ISR-безопасным и неблокирующим.
- AUX-serial (аппаратный UART) приёмного колбэка не имеет вовсе: `STM32SerialDriver.setReceiveCb = nullptr` («TODO»), доступен только поллинг `getByte` — как раз паттерн «второй ветки» Lua.

### 2.2 Приёмник: UART радиомодуля

- Порт модуля объявлен как `DEFINE_STM32_SERIAL_PORT(InternalModule, intmoduleUSART, INTMODULE_FIFO_SIZE, 0)` (`radio/src/boards/generic_stm32/module_ports.cpp`) — **RX-FIFO 128 Б, TX-буфер 0** (`radio/src/targets/taranis/board.h`).
- Драйвер `STM32SerialDriver` (`radio/src/targets/common/arm/stm32/stm32_serial_driver.cpp`), отличия от USB:
  - `sendBuffer()` — через **TX DMA** (DMA2 Stream7 для USART1), если буфер выровнен и лежит в SRAM; иначе — IRQ-путь с внешним буфером (`u.tx_buf`), который хранит **указатель** на наш буфер до конца передачи;
  - `sendByte()` при `tx_buffer.length == 0` — **синхронный** (крутится на TXE): вызов из ISR заблокировал бы USB-обработчик;
  - `stm32_usart_send_buffer()` при активной передаче **молча отбрасывает** буфер («Transmission is already in progress, abort»);
  - `txCompleted()` корректно отражает и DMA-, и IRQ-путь.
- Период кадров каналов CRSF: `INT_CROSSFIRE_PERIOD` = 4 мс при бодрейте по умолчанию (index 1 = 400000 бод, `crossfire.h`); кадр каналов ~30 Б ≈ 750 мкс на проводе. Кадры шлёт `crossfireSendPulses()` → `drv->sendBuffer()` **из mixer-задачи** (`pulsesSendChannels()`, `radio/src/tasks/mixer_task.cpp`), и `pulsesSendNextFrame()` перед отправкой проверяет `txCompleted()`.

Вывод (требование 3): ввод нельзя писать в UART модуля из ISR; нужно: ISR → FIFO → фоновый дрейн в **той же задаче, что шлёт кадры каналов** (единственный писатель TX — сериализация «бесплатно»), порциями, не задерживающими кадры каналов.

---

## 3. Что изменено (патч `edgetx-telem-input.patch`, 4 файла, +195/−8 строк)

| Файл | Изменение |
|------|-----------|
| `radio/src/telemetry/telemetry.h` | Объявления API ввода зеркала: `telemetryMirrorSetGetByte`, `telemetryMirrorAllocRxFifo`/`telemetryMirrorFreeRxFifo`, `telemetryMirrorReceiveData`, `telemetryMirrorInputFlush`, `telemetryMirrorInputDropped`. |
| `radio/src/telemetry/telemetry.cpp` | Реализация (рядом с существующим выводом `telemetryMirrorSend`): FIFO `Fifo<uint8_t,256>` (SPSC, индексы `volatile` — тот же класс, что у Lua) + флаг активности вместо `new/delete` (колбэк из ISR не может попасть на освобождённый объект); приёмный колбэк `telemetryMirrorReceiveData` (ISR → FIFO, дропы считаются); `_mirrorInputFill` (FIFO или поллинг `getByte`); `telemetryMirrorInputFlush` — выбор порта модуля, гейт `txCompleted`, отправка чанка ≤ 16 Б через `sendBuffer` (DMA; статический `alignas(4)` буфер в SRAM — драйвер DMA-пути требует выровненный буфер, а IRQ-пути — «живой» указатель). |
| `radio/src/serial.cpp` | (1) `case UART_MODE_TELEMETRY_MIRROR` в `serialSetCallBacks()`: вход по паттерну `UART_MODE_LUA` — `getByte` → `telemetryMirrorSetGetByte`; иначе `setRxCb` → FIFO + `telemetryMirrorReceiveData`; иначе очистка. При деинициализации (ctx=nullptr) всё чистится. (2) Порядок teardown в `serialInit()`/`serialStop()`: колбэки чистятся **до** `drv->deinit()` (а не после), чтобы ни один колбэк (в т.ч. поллер ввода зеркала) не держал уже освобождённый контекст драйвера. |
| `radio/src/tasks/mixer_task.cpp` | Вызов `telemetryMirrorInputFlush()` в mixer-задаче сразу после `pulsesSendChannels()`. |

Что **не** тронуто (проверено: diff предыдущей задачи байт-в-байт совпадает с `edgetx-cli-fix.patch`): CLI и его фиксы (`cli.cpp`, `usbd_cdc.cpp`, `usbd_desc.c`, `usb_driver.h`, `main.cpp`), вывод зеркала (`telemetrySetMirrorCb`/`telemetryMirrorSend`), `UART_MODE_TELEMETRY`, trainer (`UART_MODE_SBUS_TRAINER*`), GPS, LUA, EXT_MODULE.

### Алгоритм `telemetryMirrorInputFlush()` (каждый тик mixer-задачи)

1. Найти модуль с активным протокольным драйвером и **сериальным TX-портом** (`etx_module_state_t::tx`, тип `ETX_MOD_TYPE_SERIAL`) — это «телеметрийный порт модуля» в направлении radio → module (для CRSF `tx` и `rx` — один и тот же UART). Порта нет → сбросить вход в дропы (не копить устаревшее) и выйти.
2. Порт занят (`txCompleted() == false`, допустим ещё уходит кадр каналов) → выйти, повторить в следующем тике (данные остаются в FIFO).
3. Взять ≤ 16 Б из FIFO (или из `getByte` для AUX) и отправить `sendBuffer()`.

Потоки данных (VCP): `USB-ISR → FIFO(256) → mixer task → DMA → UART модуля`. Для AUX-serial: `UART RX FIFO(128) → getByte (mixer task) → UART модуля`.

---

## 4. Потокобезопасность, буферы, дропы (требование 3)

- **Сериализация с RC-трафиком.** Единственный писатель TX UART модуля в штатной работе — mixer-задача (`crossfireSendPulses` → `sendBuffer`). Наш дрейн вызывается в той же задаче после `pulsesSendChannels()`, т.е. обращения к драйверу UART модуля принципиально не пересекаются — **никаких мьютексов/критических секций не требуется** (это осознанное отступление от «просто повторить Lua»: у Lua потребитель — отдельная Lua-задача, а UART-модуля она не касается). Плюс гейт `txCompleted()` на случай, если предыдущая передача ещё идёт.
- **Не блокируется main loop.** Дрейн выполняется в mixer-задаче, работа ограничена 16 байтами (~400 мкс на проводе при 400 кБод — меньше половины периода кадров каналов 4 мс). `sendBuffer` — DMA, без ожиданий. Если порт занят — просто пропуск тика.
- **Не зависает.** Никаких циклов ожидания нет вообще. При переполнении FIFO (256 Б) байты отбрасываются и считаются: `telemetryMirrorInputDropped()` (код дропов: 1 — FIFO переполнен/модуль недоступен; данные не блокируют USB). Если модуль не активен — вход сбрасывается со счётчиком, чтобы не отправлять устаревшее.
- **ISR-безопасность.** Приёмный колбэк (USB-ISR) только пишет в lock-free SPSC FIFO (`Fifo` с `volatile widx/ridx`) и инкрементирует счётчик; вместо `new/delete` — статический FIFO + флаг активности (нет use-after-free при смене режима, в отличие от дословного копирования Lua-паттерна с `delete`).
- **Гонка «смена режима vs дрейн».** Колбэки чистятся до `drv->deinit()` (порядок исправлен в `serialInit`/`serialStop`); приоритет mixer-задачи (`tskIDLE_PRIORITY+4`) выше задачи меню (`+1`), поэтому дрейн не может быть прерван посреди вызова поллера на этом таргете. Остаточное теоретическое окно (указатель на функцию уже загружен) — того же класса, что в апстрим-паттерне Lua, и не реализуемо на данном таргете из-за приоритетов.
- **Ограничение**: ввод зеркала — один на пульта (один FIFO/поллер), как и один вывод зеркала (`telemetryMirrorSend` — одна переменная в апстриме). Два порта одновременно в режиме Telemetry Mirror поддержаны как в апстриме: последним подключившимся.

---

## 5. Сборка (воспроизводимо, инструменты — как в задаче 1)

```bash
cd /home/daniyar/blimp-workspace/edgetx-build/edgetx

# патч задачи 2 поверх дерева с фиксом CLI (уже применён)
git apply ../edgetx-telem-input.patch     # для чистого v2.12.6: сначала edgetx-cli-fix.patch

EDGETX_VERSION_TAG=2.12.6-cli-fix1-telem-input1 cmake --preset firmware \
  -DPCB=X7 -DPCBREV=TX12MK2 \
  -DCMAKE_BUILD_TYPE=Release \
  -DARM_TOOLCHAIN_DIR=/home/daniyar/blimp-workspace/edgetx-build/toolchain/xpack-arm-none-eabi-gcc-14.2.1-1.1/bin/ \
  -DPython3_EXECUTABLE=/home/daniyar/blimp-workspace/edgetx-build/venv/bin/python

PATH=/home/daniyar/blimp-workspace/edgetx-build/venv/bin:$PATH cmake --build build/fw --target firmware bootloader -j12
```

Тулчейн: xpack-arm-none-eabi-gcc 14.2.1 (GCC 14.2.1 — обязателен, см. отчёт задачи 1, раздел 3). Сборка проходит без предупреждений по изменённым файлам; проверены символы `telemetryMirrorInputFlush`, `telemetryMirrorReceiveData`, `telemetryMirrorAllocRxFifo` и версия в образе.

### Артефакты

| Файл | Назначение | Размер | SHA-256 |
|------|-----------|--------|---------|
| `/home/daniyar/blimp-workspace/edgetx-build/edgetx-tx12mk2-telem-input.bin` | Полный образ (bootloader + прошивка) для «Write Firmware» | 523 232 B | `c19c26bff77bc8908ede17f6f5a87c7b2a4020daf5952f572f830929b3b2f0db` |
| `/home/daniyar/blimp-workspace/edgetx-build/edgetx-telem-input.patch` | Патч только задачи 2 (поверх v2.12.6 + `edgetx-cli-fix.patch`) | 279 строк | `aaabfbf15209437c9915ad0109d637166acb7809e724d988cefd72eb308ff1c1` |
| `/home/daniyar/blimp-workspace/edgetx-build/edgetx-tx12mk2-full.patch` | Оба фикса целиком (применяется к чистому v2.12.6) | 517 строк | `9f41c7c7cbdf050c7e555172662359e28b528b863e85029be3e6a765846c530f` |
| `edgetx/build/fw/bootloader.bin` | Только bootloader (встроен в основной образ; изменён косметически — порядок очистки колбэков в `serial.cpp`) | 32 132 B | `be795b84d3518007d4b885f929ddec027c5c36209475dbc5a05300081b23fa1f` |

---

## 6. Как проверить на железе (операции выполняете вы; железо не трогалось!)

Прошивка — как в задаче 1 (bootloader: оба нижних трима внутрь на включении → «Write Firmware» → `edgetx-tx12mk2-telem-input.bin`).

Настройка: **Система → Оборудование → USB-VCP → «Telemetry Mirror»**; USB-режим «Serial». На ПК — COM-порт «Radiomaster TX12 Serial Port».

### Тест 1 (гарантия нашего патча: байты доходят до UART модуля)

1. Открыть COM-порт (Putty/miniterm/`python -m serial.tools.miniterm`, 115200 8N1 — скорость для VCP неважна) и **писать байты**.
2. Ожидаемое: байты появляются на TX-линии внутреннего модуля (PB6, USART1_TX). Проверить: логический анализатор/USB-UART на падах модуля; либо косвенно — на прошивке модуля с логом входящего UART; либо `serialpassthrough rfmod 0` из CLI (мост USB↔модуль) как референс «какие байты вообще доходят».
3. Проверка обратного направления (не сломано): телеметрия по-прежнему зеркалируется наружу (байты в COM от модуля), CLI-режим по-прежнему работает, trainer/GPS — без изменений.
4. Дропы: при ливне из COM > ~4 КБ/с возможны дропы (см. ограничения); они считаются `telemetryMirrorInputDropped()` (геттер в прошивке; при необходимости можно вывести в CLI/TRACES — не делал, чтобы не раздувать патч).

### Тест 2 (гипотеза из раздела 7: команды вверх по радиолинку в ELRS MAVLink)

1. ELRS: TX Link Mode = MAVLink, RX Serial Protocol = MAVLink (как у вас настроено).
2. GCS (Mission Planner и т.п.) на COM-порта пульта; отправить запрос (например, `REQUEST_DATA_STREAM` / запрос параметра).
3. **Ожидаемое по заданию**: команды уходят в модуль и далее вверх по радиолинку к FC.
4. Если команды не доходят до FC, а тест 1 при этом «в байтах на UART модуля» зелёный — причина на стороне ELRS-модуля, см. раздел 7 (стоковый ELRS сырые байты с UART пульта в uplink не пробрасывает). Быстрая дифференциация: послать не сырые MAVLink-байты, а валидные CRSF-кадры (адрес `0xC8/0xEE`, тип, CRC) — на ELRS 4.x они маршрутизируются на радиолинку (раздел 7.2).

---

## 7. Что происходит с байтами дальше: ELRS-сторона (доказано по исходникам / гипотеза)

Проверено по исходникам github.com/ExpressLRS/ExpressLRS (ветки `3.x.x-maintenance`, тег `4.1.0` (2026-07-17), `master`; дата проверки 2026-11-30).

### 7.1 Доказано кодом ELRS

- **Uplink сырых данных** (`MAVLink`-режим, `uartInputBuffer` в `src/src/tx_main.cpp` → `DataUlSender`) заполняется **только** из двух источников: USB-порта самого модуля (`TxUSB->readBytes`, функция `HandleUARTin()`) и backpack-UART (`TxBackpack`/`BackpackOrLogStrm`).
- **Вход с UART пульта (handset)** разбирается исключительно как CRSF-кадры: `CRSFHandset::handleInput()` (`src/lib/Handset/CRSFHandset.cpp`) — `alignBufferToSync()` (отбрасывает всё до sync-байта `0xC8/0xEE`) + проверка CRC. Сырые MAVLink-байты (`0xFD/0xFE`) на этом входе **отбрасываются**.
- **Для внутренних модулей `TxUSB = NullStream`**: `setupSerial()` — «This is an internal module, or an external module configured with a relay. Do not setup TxUSB.» (это же согласуется с вашим же исследованием `research-elrs-mavlink-compat.md`: «для внутреннего модуля TX12 MkII прямое USB-подключение к GCS невозможно, документация ELRS требует TX Backpack»).
- **Downlink**: raw MAVLink пишется в `TxUSB` («forward raw mavlink data to USB»), а в UART пульта уходит **конвертированная CRSF-телеметрия** (`convert_mavlink_to_crsf_telem()` → battery/GPS/vario/attitude/flight-mode). То, что вы видите в mirror, — именно этот поток (CRSF-кадры), если модуль внутренний и прошивка стоковая.
- **ELRS 4.x**: валидные CRSF-кадры, полученные от handset и адресованные устройствам за радиолинкой, маршрутизируются `CRSFRouter` → `TXOTAConnector::forwardMessage()` (`src/lib/tx-crsf/TXOTAConnector.cpp`) → `DataUlSender` → на радиолинку (адресаты `CRSF_ADDRESS_CRSF_RECEIVER`/`CRSF_ADDRESS_FLIGHT_CONTROLLER`).

### 7.2 Следствие (строгий вывод из 7.1)

На **стоковом** ELRS 3.5.0–4.1.0/master сырые байты, записанные в COM-порт пульта и дошедшие до UART модуля (наш патч гарантирует именно это), в uplink радиолинки **не попадут**: их отбросит CRSF-парсер handset-UART. Заявленное в задании ожидаемое поведение «в ELRS-режиме MAVLink это будут команды вверх по радиолинку» выполнимо в одном из случаев:

1. **Ваша прошивка внутреннего модуля отличается от стока** и принимает сырые байты с handset-UART как uplink в MAVLink-режиме (например, подобрана/изменена сборка). Тогда всё работает «как ожидается» — это **гипотеза, требует проверки на железе** (тест 2, раздел 6).
2. **GCS оборачивает uplink в CRSF-кадры** (адрес/тип/CRC), которые ELRS 4.x пробрасывает на радиолинку (7.1, последний пункт). Тогда ввод зеркала — готовый транспорт: достаточно фрейминга на стороне GCS.
3. Доработка прошивки модуля (feed handset-байт в `uartInputBuffer` в MAVLink-режиме) — вне рамок задачи (железо/прошивки модуля не трогались).

**Гипотеза (требует проверки):** какой именно случай реализован в вашей установке. Косвенный признак — наблюдавшийся вами downlink «работает»: на стоке raw MAVLink в UART пульта не пишется (см. 7.1), поэтому «работает» либо означает «байты видны в COM» (это CRSF-конвертированнаятелеметрия — для GCS как MAVLink она не распарсится), либо ваш модуль/прошивка ведёт себя иначе, чем сток (тогда и uplink, вероятно, заработает «как есть»).

### 7.3 Побочные наблюдения (доказано кодом ELRS, к сведению)

- Вставка произвольных байт в handset-UART увеличивает счётчик «плохих пакетов» парсера; `UARTwdt()` при `BadPktsCount >= GoodPktsCount` переключает baud-цикл/переподключает UART. При умеренном потоке uplink (< ~100 Б/с мусора против 250 CRSF-кадров/с) это не сработает, но при ливне мусора — возможно. Наш 16-байтовый чанк не мешает кадрам каналов (проверено расчётом в разделе 4).
- Uplink-канал ELRS в MAVLink-режиме ~300–1190 Б/с (с RC) — ограничение радиолинка, не пульта (см. ваше исследование, раздел 3).

---

## 8. Ограничения

- Железо не трогалось, git push не делался; репозитории blimp/ardupilot/ArduMotorBlimp не изменялись (кроме копии этого отчёта в backlog).
- Ввод реализован для `UART_MODE_TELEMETRY_MIRROR`; `UART_MODE_TELEMETRY` (и его TODO) не трогался (не входил в требования).
- Один вход зеркала на пульта (как и один вывод) — см. раздел 4.
- AUX-serial как источник поддержан тем же кодом (поллинг `getByte`), но на железе не проверялся (нет AUX-serial на TX12 MK2; для USB-VCP проверен символами/кодом).
- Симулятор/тесты юнит не покрывают новый код (как и Lua-паттерн); проверка — сборка + железо.
- Скорость: FIFO 256 Б; устойчивый поток без дропов — до ~4 КБ/с (16 Б × ~250 тиков mixer/с при 4 мс). Для uplink-канала ELRS (≤1.2 КБ/с) с запасом; при массированном ливне дропы считаются.

---

## 9. Ссылки

- Отчёт задачи 1 (root cause CLI, сборка, тулчейн): `/home/daniyar/blimp-workspace/the_blimp/backlog/edgetx-cli-fix.md`
- Паттерн приёма Lua (образец): `radio/src/lua/api_general.cpp` (`luaAllocRxFifo`/`luaReceiveData`/`luaSetGetSerialByte`)
- Драйвер UART модуля: `radio/src/targets/common/arm/stm32/stm32_serial_driver.cpp`, `stm32_usart_driver.cpp`; порт модуля: `radio/src/boards/generic_stm32/module_ports.cpp`
- ELRS TX (uplink/приём handset): `src/src/tx_main.cpp` (`HandleUARTin`, `setupSerial`, DL-forward), `src/lib/Handset/CRSFHandset.cpp` (`handleInput`, `alignBufferToSync`), `src/lib/tx-crsf/TXOTAConnector.cpp` (`forwardMessage`) — ExpressLRS/ExpressLRS, `3.x.x-maintenance`/`4.1.0`/`master`
- Исследование проекта по ELRS MAVLink: `/home/daniyar/blimp-workspace/the_blimp/backlog/research-elrs-mavlink-compat.md`
