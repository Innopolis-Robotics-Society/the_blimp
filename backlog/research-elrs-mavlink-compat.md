# Совместимость MAVLink 2 с радиохардом (ExpressLRS-звено)

Исследование: совместимость протокола «земля ↔ борт» MAVLink 2 с нашим железом:
Mamba F722 APP (STM32F722) + ELRS RX (EP1/EP2 2.4 ГГц) + RadioMaster TX12 MkII (внутренний ELRS 2.4 ГГц) + ELRS Backpack на пульте + наземная станция (ноутбук/RPi).

Все утверждения ниже сопровождены ссылками на первоисточники (официальная документация ExpressLRS, mavlink.io, docs.ardupilot.org, radiomasterrc.com, исходные коды github.com/ExpressLRS/ExpressLRS и github.com/ExpressLRS/Backpack). То, что не найдено в первоисточниках, явно помечено как **«не подтверждено»**.

---

## 1. Краткое резюме

1. **MAVLink в ExpressLRS появился в версии 3.5.0** (релиз 2024-09-21, фича «MAVLink-RC», PR #2753): нативный двунаправленный MAVLink (телеметрия, команды, миссии, параметры) через обычный RC-линк ELRS. Минимальные версии: **TX/RX прошивка ≥ 3.5.0, TX Backpack ≥ 1.5.0**. <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.5.0> <https://www.expresslrs.org/software/mavlink/>
2. **Утверждение старого spec «MAVLink-mode включается на TX и RX, нужен ELRS ≥ 3.5» — верно, с уточнениями**: на TX режим включается пунктом «Link Mode: Normal → MAVLink», на RX — «Serial Protocol: MAVLink» (в ELRS v3 вручную через Lua/WebUI, в v4 настройка RX происходит автоматически при смене режима TX). Дополнительно: нужен **ESP-based TX и RX** (STM32-хард не поддерживается), включение MAVLink **фиксирует telemetry ratio 1:2** и **разрешает только Hybrid или 16ch/2 switch mode** (Wide не поддерживается). <https://www.expresslrs.org/software/mavlink/>
3. **Пропускная способность на 2.4 ГГц (наш хард)**: downlink ~2375 Б/с (F1000) / ~1470 Б/с (333Hz Full) / ~590 Б/с (250Hz); uplink (вместе с RC) ~1190 / ~735 / ~300 Б/с соответственно. Для заливки параметров/миссий документация рекомендует F1000 или 333Hz Full, для полёта — 333Hz Full / 250Hz. <https://www.expresslrs.org/software/mavlink/>
4. **Цепочка**: FC ↔ RX — UART, **фиксированные 460800 8N1** в MAVLink-режиме (в CRSF-режиме по умолчанию 420000); TX ↔ Backpack — UART **460800**, сырые MAVLink-байты; Backpack ↔ GCS — **Wi-Fi UDP, порт 14550** (downlink на GCS), backpack слушает **14555** для uplink; режимы AP (SSID `ExpressLRS TX Backpack XXXXXX`, пароль `expresslrs`, IP 10.0.0.1) и STA (домашний Wi-Fi, WebUI `http://elrs_txbp.local/`). <https://www.expresslrs.org/software/mavlink/> <https://github.com/ExpressLRS/Backpack/blob/master/lib/config/config.cpp> <https://github.com/ExpressLRS/Backpack/blob/master/src/Tx_main.cpp>
5. **Для внутреннего модуля TX12 MkII прямое USB-подключение к GCS невозможно** — документация ELRS прямо требует использовать TX Backpack (Wi-Fi) для внутренних TX-модулей. USB-C пульта обслуживает EdgeTX (зарядка QC3, джойстик/симулятор, прошивка), но не MAVLink-мост. <https://www.expresslrs.org/software/mavlink/> <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>
6. **MAVLink 2 поверх ELRS работает как байтовый поток**: кадр — 12 байт накладных + payload до 255 Б (+13 байт опциональной подписи), максимум 280 Б. Signing транспортно-независим, **но**: ELRS собирает MAVLink-библиотеку с флагами `-DMAVLINK_NO_SIGN_PACKET -DMAVLINK_NO_SIGNATURE_CHECK` (не подписывает и не проверяет), а сам RX генерирует в FC **неподписанные** `RC_CHANNELS_OVERRIDE` и `RADIO_STATUS` — значит, строгий режим signing на FC сломает управление. <https://mavlink.io/en/guide/serialization.html> <https://mavlink.io/en/guide/message_signing.html> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/targets/common.ini> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx-serial/SerialMavlink.cpp>
7. **Резервные пути**: (а) отдельный Wi-Fi/serial мост на борту — уже имеющийся ESP32 (мост UWB) можно использовать как телеметрийный мост «UART ↔ Wi-Fi UDP» (prior art: ArduPilot ESP8266/DroneBridge-for-ESP32 телеметрия); (б) «Standalone Telemetry Radio Mode» TX-модуля (без пульта, USB 460800) — удобно для стендовых/лабораторных тестов; (в) AirPort (прозрачный serial-мост ELRS) официально **не рекомендован** для MAVLink с версии 3.5. <https://ardupilot.org/copter/docs/common-esp8266-telemetry.html> <https://ardupilot.org/copter/docs/common-esp32-telemetry.html> <https://www.expresslrs.org/software/mavlink/> <https://www.expresslrs.org/software/airport/>

---

## 2. Поддержка MAVLink в ExpressLRS (версии, включение, ограничения)

### 2.1 Версии

| Компонент | Минимальная версия для MAVLink | Источник |
|---|---|---|
| Прошивка TX-модуля (в т.ч. внутреннего) | **3.5.0** | <https://www.expresslrs.org/software/mavlink/> |
| Прошивка RX (EP1/EP2 и др.) | **3.5.0** | <https://www.expresslrs.org/software/mavlink/> |
| Прошивка TX Backpack | **1.5.0** | <https://www.expresslrs.org/software/mavlink/> |

- MAVLink-функция добавлена в ELRS 3.5.0 (2024-09-21) как «MAVLink-RC» (PR #2753): «Monitor real-time telemetry in Mission Planner, upload waypoint missions, change parameters while airborne, and control your craft all at the same time via the same low latency RC link»; там же — конвертация телеметрии в CRSF для EdgeTX (PR #2808). <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.5.0>
- Backpack получил «MAVLink via WiFi» (UDP-форвардинг) в релизе 1.5.0 (2024-08-31, PR #141/#154): режимы телеметрии Off / ESPNOW / WiFi выбираются через Lua. <https://github.com/ExpressLRS/Backpack/releases/tag/1.5.0>
- Текущие стабильные ветки: 3.6.x и 4.x (на момент исследования — 4.1.0, 2026-07-17). В ELRS v4 протокол RX настраивается автоматически при смене режима TX на MAVLink; Yaapu Lua работает с v4 (в v3.x — нет). <https://github.com/ExpressLRS/ExpressLRS/releases> <https://www.expresslrs.org/software/mavlink/>

### 2.2 Как включается

Пошаговая инструкция из официальной документации: <https://www.expresslrs.org/software/mavlink/>

1. TX и RX прошиты ≥ 3.5.0, сбайндены и на связи (в Lua скрипте — «C» в правом верхнем углу).
2. **RX**: выставить Serial Protocol = MAVLink.
   - ELRS v3: Lua → *Other Devices* → выбрать RX → *Serial Protocol* = MAVLink (то же — через WebUI RX, раздел *Serial Protocol*). <https://www.expresslrs.org/software/serial-protocols/>
   - ELRS v4: шаг пропускается, RX переключается автоматически.
3. **TX**: выключить RX (Link Mode нельзя менять при активном соединении) → в главном меню Lua *Link Mode* = **MAVLink** (вместо Normal).
4. Выставить packet rate/мощность; **telemetry ratio принудительно 1:2 и не изменяется в MAVLink-режиме**.
5. Подключить RX к свободному UART FC, пригодному для TLM+RC; **рекомендуется DMA-capable UART**.
6. Настройка FC (примеры из документации): ArduPilot — `SERIALx_PROTOCOL=2` (MAVLink2), `SERIALx_BAUD=460` (= 460800), `RSSI_TYPE=5` (TelemetryRadioRSSI); PX4 — `SER_TELx_BAUD=460800 8N1`, `MAV_0_RATE=9600 Б/с`; Betaflight — Telemetry Output = MAVLink, 460800 (нужен Betaflight 2025.12.0-beta+, в CLI `mavlink_radio_type=ELRS`).

Проверка соответствия формату бодов ArduPilot: значение `460` в `SERIALx_BAUD` = 460800 (таблица значений параметра), `SERIALx_PROTOCOL=2` = MAVLink2, `RSSI_TYPE=5` = TelemetryRadioRSSI. <https://ardupilot.org/copter/docs/parameters.html>

### 2.3 Ограничения режима

- **Только ESP-based TX и RX**: «if the RX/TX have WiFi, then it is ESP based. STM32 based hardware cannot support running MAVLink mode». Наши EP1/EP2 — ESP-приёмники (прошивка по Wi-Fi, могут использоваться даже как VRX-backpack), т.е. подходят. <https://www.expresslrs.org/software/mavlink/> <https://www.expresslrs.org/quick-start/receivers/hmep2400/> <https://www.expresslrs.org/hardware/backpack/esp-backpack/>
- **Telemetry ratio жёстко 1:2** (половина слотов — downlink). <https://www.expresslrs.org/software/mavlink/>
- **Switch mode**: только Hybrid или 16ch/2; Wide switch mode не поддерживается. <https://www.expresslrs.org/software/mavlink/>
- **Для внутренних TX-модулей (наш TX12 MkII)**: GCS подключается **только через TX Backpack по Wi-Fi**; USB-кабель «TX ↔ PC» для внутренних модулей не работает. <https://www.expresslrs.org/software/mavlink/>
- Рекомендация ELRS: использовать 2.4 ГГц или dual-band (LR1121) хард; 900 МГц (SX127x) — медленно. <https://www.expresslrs.org/software/mavlink/>
- На стороне FC приёмник транслирует RC как MAVLink-сообщения `RC_CHANNELS_OVERRIDE` (16 каналов, каждые 10 мс) и flow-control `RADIO_STATUS` (каждые 10 мс, поле `txbuf` = свободный процент входного буфера 1024 Б). SysID источника по умолчанию 255 (GCS), целевой SysID — 1 («Source SysID»/«Target SysID» настраиваются через Lua → Other Devices). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx-serial/SerialMavlink.cpp> <https://www.expresslrs.org/software/mavlink/>

### 2.4 Вердикт по утверждению старого spec

> «ELRS MAVLink-mode включается на TX и RX, нужен ELRS >= 3.5»

**Верно**, с уточнениями: (а) минимум — 3.5.0 для TX/RX **и 1.5.0 для TX Backpack**; (б) «включается на TX и RX» верно для 3.x (TX: *Link Mode* → MAVLink; RX: *Serial Protocol* → MAVLink), в 4.x RX переключается автоматически; (в) дополнительно требуется ESP-based TX/RX и соблюдение ограничений §2.3. <https://www.expresslrs.org/software/mavlink/>

---

## 3. Пропускная способность и тюнинг

### 3.1 Реальная пропускная способность MAVLink через ELRS (2.4 ГГц, SX128x — наш хард)

Официальная таблица «Throughput per RF Mode» (оценки ёмкости MAVLink-канала): <https://www.expresslrs.org/software/mavlink/>

| Packet Rate | OTA-пакет | Downlink (RX→TX) | Uplink (TX→RX, с RC) | Uplink (без RC) | Примечание |
|---|---|---|---|---|---|
| 50Hz | 8 Б | ~110 Б/с | ~60 Б/с | ~120 Б/с | минимум, не для телеметрии |
| 100Hz Full | 13 Б | ~435 Б/с | ~220 Б/с | ~445 Б/с | |
| 150Hz | 8 Б | ~350 Б/с | ~180 Б/с | ~360 Б/с | |
| 250Hz | 8 Б | ~590 Б/с | ~300 Б/с | ~595 Б/с | дальний полёт |
| **333Hz Full** | 13 Б | **~1470 Б/с** | **~735 Б/с** | ~1475 Б/с | рекомендован для полёта |
| 500Hz / F500 | 8 Б | ~1185 Б/с | ~595 Б/с | ~1190 Б/с | |
| **F1000** | 8 Б | **~2375 Б/с** | **~1190 Б/с** | ~2385 Б/с | рекомендован для загрузки параметров/миссий |

- Колонка «Uplink (с RC)» — обычный случай: MAVLink-данные делят uplink с RC-пакетами. «Uplink (без RC)» — режим standalone (TX без пульта). <https://www.expresslrs.org/software/mavlink/>
- На Gemini-аппаратуре downlink удваивается (две радиочасти шлют разные половины потока); dual-band LR1121 всегда работает в Gemini. Для нашего одиночного 2.4 ГГц линка это не применяется. <https://www.expresslrs.org/software/mavlink/>

### 3.2 Как считается: пакетный rate, telemetry ratio, фрагментация

Из документации «How these numbers are calculated»: <https://www.expresslrs.org/software/mavlink/>

- MAVLink-режим **форсирует telemetry ratio 1:2**: половина всех слотов — downlink (телеметрия). В uplink MAVLink-пакеты чередуются с RC-пакетами, а подтверждения uplink приходят только в телеметрийных пакетах → uplink получает ~четверть слотов, downlink — половину.
- Полезный байтаж на пакет: `U(P) = 62 / ceil(64 / P)` — «2-byte message header + partial-chunk framing», где P = 5 Б (обычный OTA-пакет 8 Б) или 10 Б («Full»-пакет 13 Б). То есть MAVLink-поток режется на блоки и несётся в OTA-пакетах по 5/10 байт, кадр MAVLink может перекрывать границы пакетов (partial chunks).
- Подтверждение доставки — один бит `stubbornAck` в заголовке каждого пакета; недоставленные данные повторно шлются «stubborn telemetry sender»-системой (важно для надёжности на дальности). <https://www.expresslrs.org/software/mavlink/>

Кодовая реализация фрагментации (uplink): куски сырых MAVLink-байтов размером до `CRSF_PAYLOAD_SIZE_MAX` = 62 байт заворачиваются в 2-байтовый заголовок `[адрес][длина]` (`CRSF_FRAME_NOT_COUNTED_BYTES = 2`); на приёмной стороне `forwardMessage()` отрезает 2 байта заголовка и складывает байты в буфер. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx-serial/SerialMavlink.cpp> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/include/crsf_protocol.h>

**Важно для нашего ПО**: в MAVLink-режиме FC получает/отдаёт на UART **чистый MAVLink-поток, а не CRSF** (CRSF используется только между модулем и EdgeTX после конвертации телеметрии). Uplink-канал данных ограничен: ~300–1190 Б/с вместе с RC — заливка миссии на 100+ точек будет идти десятки секунд, закладывать окно «заливки на земле до взлёта».

### 3.3 Влияние telemetry ratio вне MAVLink-режима (справочно)

Общая телеметрийная ёмкость ELRS (система Telemetry Burst, для CRSF/MSP телеметрии): например, 500Hz @ 1:2 — 5000 бит/с без burst / ~9922 бит/с с burst; 250Hz @ 1:2 — 2500 / ~4922 бит/с. В MAVLink-режиме эти слоты жёстко разделены 1:2 между uplink/downlink (см. §3.2). <https://www.expresslrs.org/info/telem-bandwidth/>

### 3.4 Боды UART (сводка)

| Линк | Боды | Источник |
|---|---|---|
| FC ↔ ELRS RX, **MAVLink-режим** | **460800 8N1 (фиксировано)** | <https://www.expresslrs.org/software/mavlink/>, <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp> |
| FC ↔ ELRS RX, CRSF-режим | **420000** по умолчанию (`rcvr-uart-baud`; пользовательский `RCVR_UART_BAUD=420000`) | <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/OPTIONS/options.cpp>, <https://www.expresslrs.org/software/user-defines/> |
| TX-модуль ↔ TX Backpack (UART) | **460800** (`Serial.begin(460800)` в прошивке backpack) | <https://github.com/ExpressLRS/Backpack/blob/master/src/Tx_main.cpp> |
| TX модуль (USB) ↔ GCS | **460800** («fixed baud rate for ExpressLRS MAVLink») | <https://www.expresslrs.org/software/mavlink/> |

Ответ на вопрос «420000?»: да, 420000 — это дефолтный бод **CRSF**-протокола между RX и FC; в **MAVLink**-режиме боды фиксированы на **460800** (задаётся прошивкой, не настраивается).

---

## 4. Цепочка соединений FC ↔ RX ↔ (RF) ↔ TX ↔ Backpack ↔ наземная станция

| Звено | Интерфейс | Параметры | Источник |
|---|---|---|---|
| FC (Mamba F722, наше ПО) ↔ ELRS RX (EP1/EP2) | UART, full-duplex (T/R пады RX; RX→TX-пад FC, TX→RX-пад FC) | **460800 8N1** (MAVLink-режим); RC приходит как `RC_CHANNELS_OVERRIDE` (100 Гц), flow-control `RADIO_STATUS` (100 Гц, `txbuf`); рекомендован DMA-UART | <https://www.expresslrs.org/software/mavlink/>, <https://www.expresslrs.org/quick-start/receivers/hmep2400/>, <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx-serial/SerialMavlink.cpp> |
| ELRS RX ↔ TX12 MkII (внутр. ELRS-модуль 2.4 ГГц) | Радио, LoRa SX128x (2.4 ГГц), OTA-протокол ELRS | Packet rate выбирается в Lua (см. §3.1); telemetry ratio 1:2; MAVLink режется на фрагменты в OTA-пакеты (5/10 Б), повторы через stubborn sender | <https://www.expresslrs.org/software/mavlink/> |
| TX-модуль ↔ пульт (EdgeTX) | Внутренний интерфейс модуля (CRSF), плюс MAVLink→CRSF-конвертация телеметрии для EdgeTX (датчики: GPS, АКБ, режим) | Боды фиксированы прошивками EdgeTX/ELRS — **не подтверждено** (для внутреннего модуля не настраиваются и на линк не влияют) | <https://www.expresslrs.org/software/mavlink/> |
| TX12 MkII ↔ TX Backpack | UART (backpack ↔ модуль), MAVLink пишется «как есть» (без MSP-обёртки) | **460800** (`Serial.begin(460800)`); прошивка Backpack **≥ 1.5.0**; режим: Lua → *Backpack* → *Telemetry* = **WiFi** (не «Enable Backpack WiFi»! — это режим прошивки) | <https://github.com/ExpressLRS/Backpack/blob/master/src/Tx_main.cpp>, <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/Backpack/devBackpack.cpp>, <https://www.expresslrs.org/software/mavlink/> |
| Физическое подключение backpack к TX12 MkII | — | RadioMaster заявляет «Added ExpressLRS Backpack support» для TX12 Mark II; точная схема подключения (разъём/адаптер, таргет в Configurator) — **не подтверждено**, проверить на железе. Для внутренних модулей прошивка backpack идёт через «ETX Passthrough» (USB пульта → USB Serial(Debug/VCP)) | <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>, <https://www.expresslrs.org/hardware/backpack/backpack-tx-setup/> |
| Backpack ↔ наземная станция | Wi-Fi UDP | **AP**: SSID `ExpressLRS TX Backpack XXXXXX`, пароль `expresslrs`, IP backpack 10.0.0.1 (дальность ~5–10 м). **STA**: подключение к домашней сети, WebUI `http://elrs_txbp.local/`. **UDP**: backpack → GCS на порт **14550** (дефолт `mavlinkSendPort`), backpack слушает порт **14555** (`mavlinkListenPort`) для uplink; GCS отвечает на исходный endpoint. В Mission Planner: тип UDP, порт 14550; QGC: auto-connect UDP. WebUI (вкладка MAVLink): счётчики downlink/uplink, dropped packets, buffer overflows (буфер 16 сообщений) | <https://www.expresslrs.org/software/mavlink/>, <https://github.com/ExpressLRS/Backpack/blob/master/lib/config/config.cpp>, <https://github.com/ExpressLRS/Backpack/blob/master/lib/MAVLink/MAVLink.h>, <https://github.com/ExpressLRS/Backpack/blob/master/lib/WIFI/devWIFI.cpp> |

Дополнительно:
- У TX12 MkII есть **JR-совместимый module bay** — в него можно поставить внешний ELRS-модуль (например, с собственным USB), что даёт запасной «проводной» путь (см. §5/§8). <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>, мануал: <https://cdn.shopify.com/s/files/1/0701/8066/7584/files/TX12MKII_A2.0.pdf>
- EP1/EP2 (2.4 ГГц, шина CRSF по умолчанию) прошиваются до ELRS 3.5+ и работают в MAVLink-режиме (ESP-based); в документации ELRS упоминаются как «Happymodel EP1/EP2», совместимые и с backpack-функцией. <https://www.expresslrs.org/quick-start/receivers/hmep2400/> <https://www.expresslrs.org/hardware/backpack/esp-backpack/>

---

## 5. MAVLink 2: накладные расходы и signing поверх ELRS

### 5.1 Формат кадра (накладные байты)

Источник: <https://mavlink.io/en/guide/serialization.html>

- MAVLink 2 кадр: `STX 0xFD (1) + len (1) + incompat_flags (1) + compat_flags (1) + seq (1) + sysid (1) + compid (1) + msgid (3) + payload (0–255) + CRC-16/MCRF4XX (2) [+ signature (13)]`.
- **Накладные расходы: 12 байт на кадр** без подписи, **25 байт** с подписью.
- Минимальный кадр — 12 байт (пустой ack), **максимальный — 280 байт** (подписанный кадр с полным payload 255 Б).
- MAVLink 2 обрезает завершающие нулевые байты payload перед отправкой (empty-byte payload truncation) — экономия на каналах с мелкими сообщениями. <https://mavlink.io/en/guide/mavlink_2.html>
- CRC не покрывает STX и подпись; в CRC включается CRC_EXTRA (согласованность диалектов). <https://mavlink.io/en/guide/serialization.html>

Практический смысл для ELRS: на ~600–2400 Б/с полезного канала кадр в 280 Б передаётся ~0.1–0.5 с; массовые пересылки (параметры, миссии) нужно делать на максимальном packet rate, а частоту сообщений телеметрии выбирать минимально достаточной (см. §8).

### 5.2 Signing поверх ELRS

Источники: <https://mavlink.io/en/guide/message_signing.html>, <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/targets/common.ini>, <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx-serial/SerialMavlink.cpp>

Что говорит спецификация:
- Signing — часть сериализованного кадра (бит `MAVLINK_IFLAG_SIGNED` в `incompat_flags` + 13 байт подписи: linkID (8 бит) + timestamp (48 бит) + подпись (48 бит)). Это **транспортно-независимо**: работает поверх любого байтового потока/пакетного канала, включая радиомодемы. <https://mavlink.io/en/guide/message_signing.html>
- Подпись = первые 48 бит SHA-256 от «secret_key (32 Б) + header + payload + CRC + linkID + timestamp»; timestamp должен монотонно расти для каждого потока (SysID, CompID, LinkID); ключ раздаётся через `SETUP_SIGNING` **только по защищённому каналу** (USB/проводная сеть), не должен попадать в параметры и логи. <https://mavlink.io/en/guide/message_signing.html>
- Библиотека без поддержки signing обязана **отбрасывать подписанные пакеты**; политика приёма неподписанных пакетов — на усмотрение реализации; `RADIO_STATUS` рекомендуется принимать без подписи. <https://mavlink.io/en/guide/message_signing.html>

Что делает ELRS (по коду):
- ELRS собирает `mavlink/c_library_v2` (закреплённый коммит `e54a8d2`) с флагами **`-DMAVLINK_NO_SIGN_PACKET -DMAVLINK_NO_SIGNATURE_CHECK`** — прошивки ELRS сами **не подписывают** пакеты и **не проверяют** подписи (`sig_ok = true` для подписанных пакетов). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/targets/common.ini> <https://github.com/mavlink/c_library_v2/blob/e54a8d2e8cf7985e689ad1c8c8f37dc0800ea87b/mavlink_helpers.h>
- Парсер/сериализатор закреплённой библиотеки **сохраняет блок подписи** при повторной сериализации (флаг `MAVLINK_IFLAG_SIGNED` → блок `msg->signature` пишется в буфер) — т.е. подписанные кадры GCS↔FC должны проходить через узлы ELRS без потери подписи. Это утверждение по коду; **на железе не проверено** (см. §7).
- RX генерирует в FC **собственные неподписанные** сообщения: `RC_CHANNELS_OVERRIDE` (управление, SysID 255 / `MAV_COMP_ID_TELEMETRY_RADIO`) и `RADIO_STATUS` (flow control). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx-serial/SerialMavlink.cpp>

Выводы для проекта:
1. Технически signing «проходит» сквозь ELRS как обычные байты (+13 Б/кадр, +13 байт к каждому из 280-байтовых максимумов).
2. **Строгий signing на FC включать нельзя**: иначе FC будет отбрасывать `RC_CHANNELS_OVERRIDE`/`RADIO_STATUS` от ELRS (они не подписаны) — управление пропадёт. Можно принимать подписанные сообщения от GCS наряду с неподписанными сообщениями от телеметрийного радио (`accept_unsigned` по SysID/CompID), но полноценной защиты канала это не даёт.
3. Ключ `SETUP_SIGNING` передаётся только по защищённому каналу — в нашем случае это USB/локальная сеть при подготовке, не радиолинк.
4. Альтернатива для защиты: считать радиолинк доверенным (стандартная практика для ELRS с binding phrase), а signing применять только на наземном сегменте (Backpack Wi-Fi), либо не использовать.

---

## 6. Что прошить/настроить (чек-лист)

### 6.1 Прошивки

- [ ] **Внутренний ELRS-модуль TX12 MkII**: ELRS **≥ 3.5.0** (рекомендуется свежий стабильный 3.6.x или 4.x; целевой таргет в Configurator — «RadioMaster TX12 Internal 2.4GHz TX»). Первая прошивка со стоковой — по процедуре ETX Passthrough/Wi-Fi (для 3.x с фабричной 2.x может потребоваться 2.5.2 + Repartitioner). <https://www.expresslrs.org/quick-start/transmitters/rm-internal/> <https://www.expresslrs.org/software/mavlink/>
- [ ] **RX EP1/EP2**: ELRS **≥ 3.5.0** (та же ветка, что и TX; TX и RX должны быть одной мажорной ветки — 3.x/4.x). <https://www.expresslrs.org/quick-start/receivers/hmep2400/>
- [ ] **TX Backpack**: прошивка Backpack **≥ 1.5.0** (рекомендуется свежая 1.5.x; таргет — ESP8285/ESP32C3 TX Backpack; для внутренних модулей — прошивка через «EdgeTX Passthrough»). <https://github.com/ExpressLRS/Backpack/releases/tag/1.5.0> <https://www.expresslrs.org/hardware/backpack/backpack-tx-setup/>
- [ ] **Lua-скрипт**: `elrsV3.lua` из релиза (обязательно обновить). <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.5.0>
- [ ] **EdgeTX на пульте**: ≥ 2.8.0 (f6d140e) — требование ELRS-доков для TX12 MK2. <https://www.expresslrs.org/quick-start/transmitters/rm-internal/>
- [ ] **GCS**: Mission Planner (UDP, порт 14550) или QGroundControl (на Windows — свежий daily build из-за настройки DTR «Force DTR Low» для USB). <https://www.expresslrs.org/software/mavlink/>

### 6.2 Параметры/настройки

- [ ] RX: *Serial Protocol* = MAVLink (v3 — вручную; v4 — автоматически). <https://www.expresslrs.org/software/mavlink/>
- [ ] TX: *Link Mode* = MAVLink (менять при выключенном RX); switch mode — Hybrid или 16ch/2 (Wide недоступен); telemetry ratio 1:2 (фиксируется сам). <https://www.expresslrs.org/software/mavlink/>
- [ ] Packet rate: **F1000** (или 333Hz Full) для конфигурации/заливки; **333Hz Full** (или 250Hz) для полёта. <https://www.expresslrs.org/software/mavlink/>
- [ ] Backpack: Lua → *Backpack* → *Telemetry* = **WiFi** (не использовать «Enable Backpack WiFi» — это режим обновления прошивки!). Wi-Fi AP/STA по обстановке. <https://www.expresslrs.org/software/mavlink/>
- [ ] SysID: Target SysID = SysID нашего FC (дефолт 1), Source SysID = 255 (дефолт). <https://www.expresslrs.org/software/mavlink/>
- [ ] Наше ПО FC: UART на 460800 8N1, MAVLink2; SysID борта 1; принимать `RC_CHANNELS_OVERRIDE` (16 каналов, 100 Гц) и `RADIO_STATUS` (использовать `txbuf` для flow control при заливке параметров/миссий); не требовать подписи от SysID 255/CompID `MAV_COMP_ID_TELEMETRY_RADIO`. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx-serial/SerialMavlink.cpp>
- [ ] Проводка: RX ↔ FC — отдельный UART (желательно DMA-capable), без инверторов (CRSF/MAVLink неинвертированный, full-duplex). <https://www.expresslrs.org/software/mavlink/> <https://www.expresslrs.org/quick-start/receivers/hmep2400/>

---

## 7. Что проверить на реальном железе (чек-лист непроверенных утверждений)

- [ ] **Backpack на TX12 MkII**: как физически подключается (разъём на плате/адаптер), какой таргет выбрать в Backpack Configurator; что режим *Telemetry = WiFi* действительно поднимает UDP-сервис на этой связке. RadioMaster лишь заявляет «Added ExpressLRS Backpack support». <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>
- [ ] **Прохождение подписанных MAVLink-кадров** сквозь ELRS (сохранение 13-байтового блока подписи при parse/re-serialize в RX/Backpack) на конкретных версиях прошивок — утверждение сделано по коду закреплённой `c_library_v2`, не подтверждено на железе.
- [ ] **Реальная полезная пропускная способность** (таблицы §3 — оценки): замерить фактическое время загрузки параметров и миссии через backpack Wi-Fi; проверить статистику «buffer overflows» (буфер 16 сообщений) в WebUI backpack при быстрой телеметрии.
- [ ] **Поведение при потерях пакетов**: подтверждения stubborn sender при packet rate 250/333Hz Full на реальной дистанции; деградация на 2.4 ГГц в помещении с интерференцией.
- [ ] **RC через `RC_CHANNELS_OVERRIDE`**: частота/точность микшера (100 Гц, 16 каналов, пересчёт CRSF→µs); конвенция «arm на AUX1/CH5» (из ELRS); failsafe-поведение RX в MAVLink-режиме.
- [ ] **Flow control**: что реально делает GCS с `RADIO_STATUS.txbuf`; не переполняется ли входной буфер RX (1024 Б) при заливке на F1000; как ведёт себя Betaflight-подобная логика «programmatic» (у нас — своя).
- [ ] **Свободные UART на Mamba F722 APP** (фактическое число/распиновка под наше ПО): нужно минимум 2 — один на ELRS RX (460800), один на ESP32-мост UWB/телеметрию; точная раскладка платы в рамках исследования не проверялась (**не подтверждено**).
- [ ] **Совместимость бодов 460800** на выбранном UART STM32F722 (8N1, DMA) и уровни 3.3 В с падами EP1/EP2.
- [ ] **EdgeTX-телеметрия**: конвертация MAVLink→CRSF на пульте (датчики GPS/АКБ/режим) и её влияние на bandwidth; Yaapu — только на ELRS 4.x.
- [ ] **QGC на Windows**: DTR-поведение при USB (для внешнего модуля/standalone) — на нашей связке GCS идёт по Wi-Fi, но проверить на всякий случай.

---

## 8. Выводы и рекомендации для проекта

### 8.1 Основной сценарий (реальный борт)

**MAVLink 2 в режиме ELRS «MAVLink-RC» как единый линк RC + телеметрия**, наземный сегмент — **TX Backpack → Wi-Fi UDP 14550** (единственный рабочий путь для внутреннего модуля TX12 MkII):

1. Один UART FC занят ELRS RX (460800): RC-каналы (`RC_CHANNELS_OVERRIDE`) + вся телеметрия/команды/миссии/параметры MAVLink 2. Второй UART под UWB-мост ESP32 остаётся независимым.
2. Настройки: Link Mode = MAVLink, packet rate **333Hz Full** в полёте (запас по дальности, ~1470 Б/с downlink / ~735 Б/с uplink), **F1000** на земле для заливки миссий/параметров (~2375 / ~1190 Б/с); telemetry ratio 1:2 фиксирован.
3. Симуляция/разработка ПО FC против этой топологии: интерфейс FC «видит» UART с MAVLink2-потоком (SysID 255 → SysID 1) — приём `RC_CHANNELS_OVERRIDE` + `RADIO_STATUS`, отдача `ATTITUDE`/`GLOBAL_POSITION_INT`/`BATTERY_STATUS`/`SYS_STATUS` и т.п.
4. Прошивки: ELRS TX/RX ≥ 3.5.0 (лучше 4.x), Backpack ≥ 1.5.0, Lua elrsV3.lua, EdgeTX ≥ 2.8.0. Источники: <https://www.expresslrs.org/software/mavlink/>, <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.5.0>, <https://github.com/ExpressLRS/Backpack/releases/tag/1.5.0>.
5. Ограничения, которые надо принять: uplink ниже downlink (команды/миссии «вверх» медленнее), заливка миссии — только на земле/на макс. rate, Wide switch mode недоступен, signing end-to-end не включать (см. §5).

### 8.2 Для симулятора (SITL / лаборатория)

1. **Программная модель линка**: тот же MAVLink2-поток через UDP («наземный» endpoint 14550, «борт» — свой порт, напр. 14555 — как в backpack), с эмуляцией ограничений: ~1.5 кБ/с downlink / ~0.7 кБ/с uplink, латентность пакетного rate (333 Гц → ~3 мс слоты, задержки фрагментации 5–10 Б), потери с повторами (stubborn sender). Это даёт честное поведение GCS (Mission Planner/QGC) без железа.
2. **Hardware-in-the-loop на столе**: «Standalone Telemetry Radio Mode» TX-модуля (без пульта, USB 460800) + RX на UART стенда — официально поддерживаемый режим «for bench testing and configuration»; uplink при этом вырастает (колонка «Uplink (no RC)»). <https://www.expresslrs.org/software/mavlink/>
3. Реальный пульт в симуляторе: BLE-джойстик-режим ELRS-модуля TX12 MkII («Expresslrs BLE JOYSTICK Mode», ELRS-версия) — для игрового ввода; для MAVLink-тестов использовать пункты 1–2. <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>

### 8.3 Резервные пути связи (при ограниченном харде)

| Вариант | Оценка | Источник |
|---|---|---|
| **USB-кабель от пульта к GCS** | ❌ Не работает для внутреннего модуля (наш случай); работает для внешних модулей с USB (460800). Альтернатива: внешний ELRS-модуль в JR-бей TX12 MkII с USB для проводного подключения на земле | <https://www.expresslrs.org/software/mavlink/>, <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller> |
| **ESP32 на борту как телеметрийный мост** (UART FC ↔ Wi-Fi UDP) | ✅ Возможен: это полноценный резервный/наземный канал (prior art: ArduPilot ESP8266-телеметрия — GCS по UDP; DroneBridge for ESP32 — bidirectional serial↔Wi-Fi/BLE/ESP-NOW, MAVLink, UART 115200 по умолчанию). Требует 1 свободный UART FC (у нас ESP32 уже занят UWB-мостом — нужен второй UART или мультиплекс) | <https://ardupilot.org/copter/docs/common-esp8266-telemetry.html>, <https://ardupilot.org/copter/docs/common-esp32-telemetry.html> |
| **Отдельный Wi-Fi/serial мост (внешний, напр. ESP8266/ESP32-модуль на TELEM-порт)** | ✅ Рабочий, проверенный паттерн; на нашем харде дублирует предыдущий пункт | <https://ardupilot.org/copter/docs/common-esp8266-telemetry.html> |
| **AirPort ELRS (прозрачный serial-мост)** | ⚠️ Официально **не рекомендован** для MAVLink с ELRS 3.5; полностью заменяет RC-линк (нужна вторая пара TX+RX), боды ограничены OTA-скоростью (напр. 333Hz Full Res → 14400/9600 бод), буфер 64 Б с выбросом при переполнении, нет повторов | <https://www.expresslrs.org/software/airport/> |
| **MAVLink over CRSF (passthrough) в обычном CRSF-режиме** | Не нужен: MAVLink-режим ELRS делает то же самое эффективнее (нативный поток, stubborn sender, flow control) | <https://www.expresslrs.org/software/mavlink/> |

**Итоговая рекомендация**: строить «земля ↔ борт» на ELRS MAVLink-режиме (MAVLink 2, минимальный собственный диалект поверх common), наземный доступ — через backpack Wi-Fi UDP 14550; в симуляторе — программная модель того же интерфейса с честными ограничениями пропускной способности; ESP32-мост на борту держать как резервный канал и канал для лаборатории.

---

Исследование выполнено AI-агентом; перед использованием на железе проверить пункты раздела 7.
