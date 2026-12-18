# Железо

## Полётный контроллер — Mamba F722 APP

| Параметр | Значение |
|----------|----------|
| Бетафлайт-таргет | `MAMBAF722_2022B` (Diatone) — **определён на стенде 2026-11-29** |
| MCU | STM32F722, 216 МГц, Vref 3.29 В |
| IMU | **ICM42688P** (SPI, gyro + accel) |
| Барометр | **DPS310** (I2C) |
| OSD | MAX7456 |
| Стартовая прошивка | Betaflight 4.3.0 (MSP API 1.44) |
| Приёмник | UART1 (`serial 0` = SERIALRX), провайдер **CRSF** |
| Пин-аут | TODO — перенести из Betaflight-таргета MAMBAF722_2022B **как справку по пинам** (код не заимствуем) |

## Периферия борта

| Узел | Подключение | Протокол | Примечание |
|------|-------------|----------|------------|
| 4 × ESC | моторные выходы FC | DShot300/600 | bidirectional (реверс) — см. mixer |
| ELRS RX | UART | CRSF | пульт: команды управления |
| ESP (мост UWB) | UART | см. [protocol.md](protocol.md) | приём UWB-позиции |
| UWB-tag (1 шт) | к ESP | — | единственная метка; курс — с IMU/компаса |
| АКБ | ADC FC | — | мониторинг напряжения, failsafe |

> Контур управления замкнут на борту: UWB-позиция приходит в FC, автопилот
> работает автономно; радиоканал (ELRS) — команды и телеметрия.
> Полная схема соединений всего железа (борт + земля + флот) —
> в `the_blimp/backlog/software-plan.md`, раздел 2.1.

## Конфигурация прошивки — `src/blimp_config.h`

Все ручки (модель MCU, тактирование, UART/SPI/таймеры, пины, боды,
таймауты failsafe, пороги батареи) вынесены в **`src/blimp_config.h`**.
Каждое значение переопределяется без правки файла — флагом компилятора
(`-DBLIMP_ESP_UART_BAUD=115200U`) или правкой дефайна.

| Группа дефайнов | Что настраивается |
|---|---|
| `BLIMP_MCU_MODEL`, `BLIMP_HSE_HZ`, `BLIMP_SYSCLK_HZ` | MCU и тактирование |
| `BLIMP_LOOP_HZ` | частота суперцикла |
| `BLIMP_ESP_UART_*` | UART-мост ESP (UWB), включая пины и AF |
| `BLIMP_CRSF_UART_*` | UART для CRSF/ELRS |
| `BLIMP_RADIO_UART_*` | UART радиолинка ELRS в MAVLink-режиме (460800 8N1), пины и AF |
| `BLIMP_HEARTBEAT_PERIOD_MS`, `BLIMP_SYS_STATUS_PERIOD_MS`, `BLIMP_LOCAL_POSITION_PERIOD_MS`, `BLIMP_UWB_STATUS_PERIOD_MS` | периоды исходящей телеметрии (рейт-планировщик link) |
| `BLIMP_TXBUF_PAUSE_PCT`, `BLIMP_TXBUF_RESUME_PCT` | flow control по `RADIO_STATUS.txbuf` |
| `BLIMP_IMU_SPI_*` | SPI и пины IMU |
| `BLIMP_DSHOT_*` | таймер/пины моторов, DShot300/600 |
| `BLIMP_BATT_ADC_*`, `BLIMP_BATT_*_MV` | ADC батареи, делитель, пороги |
| `BLIMP_RC_TIMEOUT_MS`, `BLIMP_UWB_TIMEOUT_MS` | таймауты failsafe |

Значения по умолчанию — заглушки (TODO): уточняются по фактической плате.
Также от модели MCU зависят `src/board/stm32f722_flash.ld` (объёмы памяти)
и имя startup-файла в `cmake/firmware.cmake`.

## Что уточнить/проверить на стенде

- [ ] Точная модель FC и её пин-аут (UART-порты: какой под ELRS, какой под ESP).
- [ ] Тактирование и питание платы, вывод консольного UART.
- [ ] Совместимость UART ESP ↔ FC (уровни, baud, стабильность).
- [ ] Протокол DShot на конкретных ESC (частота, bidirectional).

## Состояние стенда (2026-11-30) — радиолинк работает ✅

| Устройство | Прошивка | Настройки |
|---|---|---|
| Пульт TX12 MK2 | EdgeTX 2.12.6 (официальная, была 2.8.0-selfbuild) | USB-VCP = CLI |
| Внутренний ELRS-модуль (ESP32) | ExpressLRS **4.1.0** | фраза привязки хранится отдельно, регдомен **ISM 2400** |
| Приёмники EP1/EP2 (ESP8285) | ExpressLRS **4.1.0** (были 2.0 с завода) | фраза привязки хранится отдельно, регдомен **ISM 2400** |

Проверено (через Betaflight MSP, UART1 = SERIALRX, CRSF): `RXLOSS` отсутствует,
RX rate 501 Гц, каналы приходят (ch1-3 = 1500, ch4 = 989, ch5-8 = 1000).
Binding phrase хранится в `tools/logs/elrs-bindphrase.txt` (в git не коммитится).

Известные особенности стенда:
- usbipd: после каждого ребута/переподключения железа — `tools/attach_usb.sh`;
  DTR/break не проходят — из моста `rfmod` выход только физическим переподключением.
- **CLI пульта на EdgeTX 2.12.6 не отвечает** (проблема USB-стека, воспроизводится
  и с Windows напрямую; исходники изучены — баг в состоянии инициализации).
  Обход: Lua ExpressLRS для модуля, Betaflight для приёмников. Возврат CLI —
  отдельная задача (сброс миграции настроек / перепрошивка).
- Прошивка модуля: либо ELRS Configurator (метод WiFi — через Lua → WiFi
  Connectivity), либо ETX Passthrough (требует CLI пульта).

## Пульт: кастомный EdgeTX с рабочим CLI (2026-11-30) ✅

Официальный EdgeTX 2.12.6 имел три дефекта USB-VCP (root cause: `backlog/edgetx-cli-fix.md`):
потеря RX-колбэка CLI при bus-reset (регрессия 2.8→2.12), дескрипторы USB для Windows
(апстрим #8082), битый TX-ринг CDC (апстрим #8148). Собрана кастомная прошивка
`edgetx-tx12mk2-cli.bin` (патч: `/home/daniyar/blimp-workspace/edgetx-build/edgetx-cli-fix.patch`).

Проверено на железе: CLI жив, **переживает usbipd bus-reset**, мост `rfmod` больше
не залипает (hangup через DTR работает). Известная мелочь: bridge-режим `rfmod 0`
молчит на порту модуля (гипотеза — polarity/конфиг порта в modulePortInitSerial,
`ETX_Pol_Normal`); не блокер — модуль работает,телеметрия через него идёт.
