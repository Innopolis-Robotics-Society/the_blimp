# Прошивки радиоаппаратуры дирижабля (пульт + внутренний ELRS-модуль + приёмник + backpack)

Исследование: RadioMaster TX12 MkII (EdgeTX, внутренний ELRS 2.4 ГГц, ELRS Backpack) + Happymodel EP1/EP2 (ELRS 2.4 ГГц, Mamba F722 UART1). Симптомы: приёмник быстро мигает, линка нет, elrsV3.lua не подключается к модулю, Bind не срабатывает, `serialpassthrough rfmod 0 420000` даёт «молчащий» модуль.

Все утверждения сопровождены ссылками на первоисточники (edgetx.org / manual.edgetx.org, github.com/EdgeTX/edgetx, expresslrs.org, github.com/ExpressLRS/ExpressLRS, github.com/ExpressLRS/Backpack, radiomasterrc.com). То, что не найдено в первоисточниках, явно помечено как **«не подтверждено»**. Дата исследования: 2026-11-30.

---

## 1. Краткое резюме

1. **Совместимость ELRS — по мажорной версии**: «первое число в версии TX-модуля и приёмника должно совпадать»; при несовпадении «не сработает НИ ОДИН из методов бинда». Мажорные версии OTA несовместимы: ELRS 4.0.0 прямо заявляет «Not compatible with ExpressLRS 3.x.x, 2.x.x, or 1.x.x». <https://www.expresslrs.org/quick-start/binding/> <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.0.0>
2. **Актуальные версии на 2026-11-30**: EdgeTX **2.12.6** (2026-11-29, стабильная; ветка 2.11.x также поддерживается), ExpressLRS **4.1.0** (2026-07-17, стабильная; последняя 3.x — 3.6.4 от 2026-06-08), Backpack **1.5.9** (2026-07-22). <https://github.com/EdgeTX/edgetx/releases> <https://github.com/ExpressLRS/ExpressLRS/releases> <https://github.com/ExpressLRS/Backpack/releases>
3. **Таргеты в ELRS Configurator**: для внутреннего модуля — категория `RadioMaster 2.4 GHz`, устройство **`RadioMaster TX12 Internal 2.4GHz TX`**; для приёмника — категория `Happymodel 2.4 GHz`, устройство **`HappyModel EP1/EP2 2.4GHz RX`**. <https://www.expresslrs.org/quick-start/transmitters/rm-internal/> <https://www.expresslrs.org/quick-start/receivers/hmep2400/>
4. **С завода EP1/EP2 поставляются с ExpressLRS 2.0** (мануал приёмника), а быстрое непрерывное мигание (25 мс) означает **не bind, а WiFi-режим**; bind-режим — это «двойное мигание с паузой». Если на приёмнике остался 2.x, а модуль прошит 3.x/4.x — бинд невозможен в принципе. <https://cdn.shopify.com/s/files/1/0609/8324/7079/files/EP1_-1.1_1.pdf> (стр. PDF EP1/EP2, см. §5) <https://www.expresslrs.org/quick-start/led-status/>
5. **elrsV3.lua устарел**: с ELRS 4.0 официальный скрипт снова называется `elrs.lua` и «работает со всеми версиями ExpressLRS вплоть до 2.0»; при установке `elrs.lua` нужно удалить `elrsV3.lua`/`elrsV3.luac`. Если скрипт висит на «Loading...» — это, как правило, модель не настроена на Internal RF = CRSF (или Internal Module Type ≠ CRSF), а не поломка модуля. <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.0.0> <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>
6. **ETX Passthrough — это не просто `serialpassthrough`**: официальный флоу (ETXinitPassthrough.py из репо ExpressLRS) сначала делает `set pulses 0`, `set rfmod 0 power off`, `set rfmod 0 bootpin 1`, `set rfmod 0 power on`, `set rfmod 0 bootpin 0` (вход модуля в bootloader) и только затем `serialpassthrough rfmod 0 420000`, после чего esptool работает на 420000. Один только `serialpassthrough` без power/bootpin-цикла не вводит ESP-модуль в загрузчик. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/python/ETXinitPassthrough.py>
7. **Backpack в бинде приёмника не участвует**: его «Bind» связывает TX Backpack с VRX Backpack (очки), а не с RC-приёмником; актуальная прошивка 1.5.9, для нашего пульта таргет `RadioMaster TX12 Internal 2.4GHz TX` (прошивка `ESP_TX_Backpack`, esp8285, методы `etx`/`wifi`). <https://www.expresslrs.org/hardware/backpack/esp-backpack/> <https://github.com/ExpressLRS/Backpack/blob/master/hardware/targets.json>

---

## 2. Диагноз текущего состояния

### Что известно из нашего опыта (проверено на железе)

- Пульт RadioMaster TX12 MkII (внутренний ELRS 2.4 ГГц + ELRS Backpack), EdgeTX со штатным CLI (команды `ls/read/readsd/testsd/beep/play/set/serialpassthrough/reboot`), настройка USB-VCP с вариантами CLI / Lua / Telem Mirror / OFF.
- Приёмник Happymodel EP1/EP2 припаян к Mamba F722 APP на UART1; светодиод быстро мигает; линка с пультом нет.
- `elrsV3.lua` раньше открывался, сейчас не подключается к модулю; команда Bind не срабатывала.
- Через `serialpassthrough rfmod 0 420000` модуль «молчит»; RC-кадры модулю не шлются, хотя в Model Settings стоит Internal RF = CRSF; `set rfmod 0 power on` выполнялся.

### Гипотезы (в порядке вероятности)

| # | Гипотеза | Обоснование из первоисточников |
|---|---|---|
| Г1 | **Мажорная версия прошивок TX-модуля и RX не совпадает** (например, RX — 2.x с завода, модуль — 3.x/4.x, или наоборот). Тогда не работает ни бинд, ни линк. | «The first number in the Version string should match… If your firmware versions are incompatible, NONE of the methods below will work» <https://www.expresslrs.org/quick-start/binding/>; с завода EP1/EP2 — ELRS 2.0 <https://cdn.shopify.com/s/files/1/0609/8324/7079/files/EP1_-1.1_1.pdf> |
| Г2 | **Приёмник сейчас не в bind-режиме, а в WiFi-режиме**: быстрое мигание 25 мс = WiFi On, а bind — двойное мигание с паузой. EP-приёмник автоматически уходит в WiFi, если не получает валидных CRSF-кадров. | Таблица LED <https://cdn.shopify.com/s/files/1/0609/8324/7079/files/EP1_-1.1_1.pdf>, <https://www.expresslrs.org/quick-start/led-status/>; Auto WiFi On Interval <https://www.expresslrs.org/quick-start/receivers/updating/> |
| Г3 | **Lua «не подключается» из-за конфигурации пульта, а не модуля**: скрипт висит на «Loading...», если текущая модель не использует Internal RF = CRSF / Internal Module Type ≠ CRSF; либо несовместима пара «скрипт↔прошивка» (elrsV3.lua для v2/v3; для v4 — `elrs.lua`). | <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>, <https://www.expresslrs.org/quick-start/transmitters/tx-prep/#rf-protocol> |
| Г4 | **ETX Passthrough выполнялся без входа модуля в bootloader**: официальная последовательность включает `set rfmod 0 power off/bootpin 1/power on/bootpin 0` до `serialpassthrough`; без неё esptool не «достучится» до ESP, и модуль будет «молчать». | <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/python/ETXinitPassthrough.py> |
| Г5 | **«RC-кадры не шлются» во время passthrough — это норма**: команда `serialpassthrough` в EdgeTX делает `pulsesStop()` (кадры CRSF прекращаются на время моста). Оценивать «шлёт/не шлёт» можно только вне passthrough. | <https://github.com/EdgeTX/edgetx/blob/v2.12.6/radio/src/cli.cpp> (функция `cliSerialPassthrough`) |
| Г6 | **Устаревший EdgeTX**: для TX12 MK2 ETX Passthrough требует EdgeTX ≥ 2.8.0 (f6d140e); в старых сборках прошивка модуля через passthrough не работает (для Zorro известен случай неудачи на раннем 2.7.0). Плюс исправления USB-CLI/Lua-скриптов входили в 2.11.9/2.12.3/2.12.5/2.12.6. | <https://www.expresslrs.org/quick-start/transmitters/rm-internal/>, <https://github.com/EdgeTX/edgetx/releases/tag/v2.11.9>, <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.3>, <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.5>, <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.6> |
| Г7 | Приёмник «втянут» в bootloader землёй по UART (некоторые FC тянут RX-пад вниз): LED горит постоянно даже без TX. У нас EP висит на UART1 Mamba F722 — проверить. | «There are Flight Controllers that will pull the RX pads LOW which will put the ESP-based receivers into Bootloader Mode unintentionally. A solid LED … is a sign they are in Bootloader Mode» <https://www.expresslrs.org/quick-start/receivers/hmep2400/> |

---

## 3. Прошивка пульта (TX12 MkII)

### 3.1 Версии внутреннего модуля и как отличить

- TX12 Mark II продаётся в вариантах **ELRS** и **CC2500**, каждый в исполнении **FCC** и **EU LBT**. Спецификация: «RF Chip: ExpressLRS (ELRS) / CC2500»; «Internal RF Options: CC2500, ELRS 2.4GHz». ELRS (FCC) «pre-installed with ExpressLRS ISM FW», ELRS LBT — «ExpressLRS CE EU domain LBT FW (limited to 100mW)». <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller> <https://cdn.shopify.com/s/files/1/0701/8066/7584/files/TX12MKII_A2.0.pdf>
- Отличить: наклейки «ELRS» на упаковке и на JR-гнезде («There are stickers marked with "ELRS" attached to your radio packaging or boxes, as well as on the JR module bays») <https://www.expresslrs.org/quick-start/transmitters/rm-internal/>; программно — в Model Setup присутствует Internal RF = CRSF (для CC2500-версии вместо ELRS доступен Multi/CC2500-протоколы: Corona, Hitec, Futaba S-FHSS, FrSky D16/D8, RadioLink, Graupner HoTT) <https://cdn.shopify.com/s/files/1/0701/8066/7584/files/TX12MKII_A2.0.pdf>.
- Внутренний ELRS-модуль — ESP-based (esp8285, поддерживает WiFi-прошивку и ETX Passthrough), что подтверждается и таргетом backpack: `"RadioMaster TX12 Internal 2.4GHz TX" … "platform": "esp8285"`. <https://www.expresslrs.org/quick-start/transmitters/rm-internal/> <https://github.com/ExpressLRS/Backpack/blob/master/hardware/targets.json>
- Плата пульта: STM32F407 (обновление с STM32F207). <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>

### 3.2 Штатная и актуальная прошивка EdgeTX

- С завода: «TX12MKII is pre-installed with factory approved EdgeTX firmware» / «EdgeTX operating system installed from the factory». **Точная версия заводской прошивки не подтверждена** (в мануале и на сайте не указана). <https://cdn.shopify.com/s/files/1/0701/8066/7584/files/TX12MKII_A2.0.pdf> <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>
- TX12 Mark II поддерживается EdgeTX начиная с 2.8: «RadioMaster TX12 Mark II (since v2.8)». <https://edgetx.org/supportedradios/>
- Актуальные стабильные релизы: **v2.12.6** (2026-11-29, «recommended for anyone already on 2.12.x») и **v2.11.9** (2026-11-29, ветка 2.11 продолжает поддерживаться с упором на багфиксы); v3.0.0-rc1 — prerelease. <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.6> <https://github.com/EdgeTX/edgetx/releases/tag/v2.11.9> <https://github.com/EdgeTX/edgetx/releases>
- Рекомендация для нашего пульта (STM32F4, B&W 128×64): **EdgeTX 2.12.6**. Примечание: F2-радио (старый TX12 без MkII) сняты с поддержки после 2.11 — к нам не относится. <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.6>

### 3.3 Где скачивать и как прошивать

- **EdgeTX Buddy** (buddy.edgetx.org): выбрать версию и модель → «Download .bin» → положить в папку `Firmware` на SD → войти в DFU/Bootloader (выключить питание, зажать два горизонтальных трима и кнопку питания) → «Write Firmware». Либо «Flash via USB» прямо из Buddy (DFU, устройство «STM32 Bootloader»; при проблемах с драйверами — ImpulseRC Driver Fixer). <https://www.expresslrs.org/quick-start/transmitters/rm-internal/> <https://manual.edgetx.org/installing-and-updating-edgetx/update-from-opentx-to-edgetx-1>
- **Через SD/Bootloader**: прошивка `edgetx-firmware-vX.X.X.zip` с GitHub Releases → нужный `.bin` в `Firmware` на SD → сначала «Flash bootloader» из меню SD, затем загрузка в bootloader-режиме (T4+T1 к центру при включении) → «Write Firmware». SD-контент для B&W 128×64 — архив `bw128x64.zip`. <https://manual.edgetx.org/installing-and-updating-edgetx/update-from-an-earlier-version-of-edgetx-using-the-bootloader>
- **Companion** — также поддерживается (на странице товара: «Upgrade Method: USB/SD card & EdgeTX Buddy online or EdgeTX Companion PC software»). <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>
- Перед обновлением — бэкап SD (режим USB Storage) — прямо предписан инструкцией. <https://manual.edgetx.org/installing-and-updating-edgetx/update-from-an-earlier-version-of-edgetx-using-the-bootloader>

### 3.4 USB-VCP / CLI / Lua: особенности и известные проблемы

- Режим **USB-VCP** рекомендуется ставить в `CLI` «for radios with internal ExpressLRS RF modules in order to do firmware updates». <https://manual.edgetx.org/bw-radios/radio-settings/hardware>
- Если Internal RF = CRSF, EdgeTX **скрывает опцию OFF** в USB-VCP и автоматически переключает USB-VCP на CLI (PR #1957, merged 2022-05-30: «Stops listing OFF as an option on USB-VCP menu, if internal RF module is set to CRSF (to allow pass-through flashing)»). Если у нас в меню виден OFF — версия прошивки старее этого изменения либо это иная ветка; сверить версию в SYS → Version. <https://github.com/EdgeTX/edgetx/pull/1957>
- CLI-команды: базовые `ls/read/readsd/testsd/beep/play/set/reboot`, `serialpassthrough` доступна при `ENABLE_SERIAL_PASSTHROUGH`, синтаксис `serialpassthrough <port type> [<port number>] [<baudrate>] [sport|ppm] [hangup]`; `set rfmod <N> power on|off` и `set rfmod <N> bootpin <0|1>`, `set pulses 0|1`. <https://github.com/EdgeTX/edgetx/blob/main/docs/development/cli-commands.md> <https://github.com/EdgeTX/edgetx/blob/v2.12.6/radio/src/cli.cpp>
- `serialpassthrough rfmod <N> <baud>` **останавливает RC-пульсацию** (`pulsesStop()`) на время сессии и при выходе обесточивает модуль; бод можно менять на лету сменой скорости хост-порта. <https://github.com/EdgeTX/edgetx/blob/v2.12.6/radio/src/cli.cpp>
- Известные исправления, влияющие на ELRS Lua/USB-CLI (актуальны для старых сборок):
  - 2.11.9: USB-улучшения, «ability to update external modules via USB-CLI»; фикс прокрутки колесом в «ExpressLRS Lua script» (#7871). <https://github.com/EdgeTX/edgetx/releases/tag/v2.11.9>
  - 2.12.3: «rotary encoder sometimes inoperative after LUA script exit (#7684)». <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.3>
  - 2.12.5: «excessive lua telemetry could cause an EM crash (#7773)». <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.5>
  - 2.12.6: фиксы CLI: «add missing format args in serialpassthrough errors (#7433)», «don't dereference missing command arguments (#8064)»; фича «serialpassthrough to the external module (#7927)». <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.6>
  - 2.12.0: Buddy/Companion «can download and install the ExpressLRS Lua tool as part of update checks». <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.0>
- Постоянное Known Limitation (2.11.x/2.12.x): не поднимать выше 250 Hz packet rate при использовании MPM как wireless trainer вместе с CRSF/ELRS. <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.6>
- Требования ExpressLRS к ОС пульта: EdgeTX ≥ 2.4.0 (CRSFShot/Mixer Sync); для ETX Passthrough на TX12 MK2 — минимум EdgeTX 2.8.0 (f6d140e). <https://www.expresslrs.org/quick-start/transmitters/tx-prep/> <https://www.expresslrs.org/quick-start/transmitters/rm-internal/>

---

### 3.5 Backpack на пульте (ExpressLRS Backpack)

- **Актуальная прошивка ExpressLRS Backpack: 1.5.9 (2026-07-22)**; ветка 1.5.x активна (1.5.7 — «CRSF telemetry accessible over WIFI as UDP broadcast», 1.5.8 — фиксы TLM WiFi/head tracker). <https://github.com/ExpressLRS/Backpack/releases/tag/1.5.9> <https://github.com/ExpressLRS/Backpack/releases>
- Таргет для нашего пульта: `"tx12" → product_name "RadioMaster TX12 Internal 2.4GHz TX", firmware "ESP_TX_Backpack", platform esp8285, upload_methods ["etx","wifi"]`. <https://github.com/ExpressLRS/Backpack/blob/master/hardware/targets.json>
- **Роль в бинде/настройке модуля — отсутствует.** Backpack — «add-on device that facilitates wireless communication between an ExpressLRS module and another device (e.g. a Video Receiver on your goggles) using the ESPnow protocol»: VTX Administrator (синхронизация каналов VTX/VRX), DVR, headtracking, телеметрия ESPNOW, race timers, MAVLink-via-WiFi. Его кнопка `Bind` связывает **TX Backpack ↔ VRX Backpack**, а не с RC-приёмником. <https://www.expresslrs.org/hardware/backpack/esp-backpack/> <https://github.com/ExpressLRS/Backpack/releases/tag/1.5.0>
- Полезное: через Lua есть «Enable Backpack WiFi» (обновление прошивки backpack) и `Version` в меню Backpack Options. <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>

---

## 4. Прошивка внутреннего ELRS-модуля

### 4.1 Версии и таргет

- Актуальная стабильная версия ExpressLRS — **4.1.0** (2026-07-17); предыдущее мажорное — 4.0.0 (2026-02-06); ветка 3.x поддерживается (последняя **3.6.4**, 2026-06-08). <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.1.0> <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.0.0> <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.6.4>
- **Таргет в ELRS Configurator**: категория `RadioMaster 2.4 GHz`, устройство **`RadioMaster TX12 Internal 2.4GHz TX`** (в списке также Zorro / TX16S Internal / Boxer Internal / Pocket Internal / MT12 Internal). Методы прошивки: `WiFi`, `EdgeTXPassthrough`. <https://www.expresslrs.org/quick-start/transmitters/rm-internal/>
- В ELRS 4.0 поддержка STM32-харда удалена («Support for STM32-based hardware has been removed») — на наш ESP-based внутренний модуль и ESP-приёмники EP1/EP2 это не влияет. <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.0.0>
- Сборка: <https://www.expresslrs.org/quick-start/installing-configurator/> (ExpressLRS Configurator, вкладка «Official Releases»).

### 4.2 Прошивка через ETX Passthrough (пошагово)

Требования (официальный чек-лист): EdgeTX ≥ 2.8.0 (f6d140e) для TX12 MK2; USB-VCP = `CLI` (SYS → PAGE → Hardware → Serial Ports → USB-VCP); при подключении USB выбрать «USB Serial (VCP)»; на ПК драйверы STMicroelectronics VCP (Windows: пакет stsw-stm32102); в текущей модели Internal RF = CRSF. <https://www.expresslrs.org/quick-start/transmitters/rm-internal/>

1. ELRS Configurator: версия (например, 4.1.0), категория `RadioMaster 2.4 GHz` → `RadioMaster TX12 Internal 2.4GHz TX`.
2. Flashing Method = `EdgeTXPassthrough`.
3. Firmware Options: Regulatory Domain (обязательно), Binding Phrase (настоятельно рекомендуется), Local WiFi Credentials (удобно для будущих WiFi-обновлений).
4. «Flash» → дождаться зелёной полосы Success → отключить USB → проверить версию в Lua-скрипте. <https://www.expresslrs.org/quick-start/transmitters/rm-internal/>

Что делает Configurator «под капотом» (можно воспроизвести вручную через CLI) — последовательность из `ETXinitPassthrough.py`:

```
set pulses 0
set rfmod 0 power off
set rfmod 0 bootpin 1
set rfmod 0 power on
set rfmod 0 bootpin 0
serialpassthrough rfmod 0 420000
```

после чего esptool прошивает на 420000 (`--passthrough --before no_reset --after hard_reset write_flash … 0x10000 firmware.bin`). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/python/ETXinitPassthrough.py> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/python/binary_flash.py>

**Важно для WiFi-пути**: при обновлении с заводского/старого 2.x до 3.x/4.x через WiFi сначала нужно поставить 2.5.2 и Repartitioner (`repartitioner.bin`); «Updating to 3.x via UART or ETX Passthrough doesn't require 2.5.2 firmware or the Repartitioner». <https://www.expresslrs.org/quick-start/transmitters/rm-internal/>

### 4.3 Требования к бинду

- Одинаковая **мажорная версия** TX и RX (см. §6) и либо общий **Binding Phrase**, либо классический бинд. <https://www.expresslrs.org/quick-start/binding/>
- Binding Phrase задаётся при сборке в Configurator (и через WebUI с ELRS 3.0+; с ELRS 4.1 — также прямо с пульта, новая Lua-утилита). <https://www.expresslrs.org/quick-start/binding/> <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.1.0>
- Классический бинд (без phrase): выключить пульт → 3 раза подать питание на RX (выключить в течение 2 с после загорания LED) → LED должен «двойно мигать» → включить пульт → SYS → Tools → ExpressLRS → `[Bind]` → LED горит постоянно = успех. <https://www.expresslrs.org/quick-start/binding/>
- С ELRS 3.4.0 приёмник можно ввести в bind-режим даже с заданным Binding UID (3× power cycle / кнопка 1.5 с / `bind_rx` в Betaflight 4.5+); на версиях 3.3.2 и старее приёмник с phrase в bind-режим не входит и кнопка `[Bind]` бесполезна. <https://www.expresslrs.org/quick-start/binding/> <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>

---

## 5. Приёмник Happymodel EP1/EP2

### 5.1 Прошивка и версии

- **С завода: «Wireless Protocol: ELRS 2.0 pre-installed»** (мануалы EP1/EP2, hosted на radiomasterrc.com). Интерфейс — CRSF. EP1: внешняя T-антенна, 0.8 г; EP2: встроенная керамическая антенна, 0.4 г; оба 10×10 мм, питание 5 В. <https://cdn.shopify.com/s/files/1/0609/8324/7079/files/EP1_-1.1_1.pdf> <https://cdn.shopify.com/s/files/1/0609/8324/7079/files/EP2_-1.1_2.pdf>
- Актуальная версия прошивки — общая для всех ESP-приёмников: **4.1.0** (либо 3.6.4 в ветке 3.x). <https://github.com/ExpressLRS/ExpressLRS/releases>
- Таргет в Configurator: `Happymodel 2.4 GHz` → **`HappyModel EP1/EP2 2.4GHz RX`** (для EP Dual — отдельный таргет). Файл прошивки для EP1/EP2 — `firmware.bin.gz`, заливается как есть. <https://www.expresslrs.org/quick-start/receivers/hmep2400/>
- Проверить текущую версию: Lua-скрипт → Other Devices → RX → Version Line (например, «3.2.1 … 8dbbdb»), либо баннер WebUI при подключении к WiFi приёмника. <https://www.expresslrs.org/quick-start/receivers/firmware-version/>

### 5.2 Обновление

- **Через Passthrough (FC)**: прошивочник ELRS Configurator, метод `Passthrough` (через Betaflight-протокол на FC); важно: закрыть конфигуратор FC, переподать питание, корректная распиновка (RX приёмника → TX FC и наоборот, неинвертированный UART), Serial RX на нужном UART, протокол `CRSF`, `serialrx_inverted = off`, `serialrx_halfduplex = off`. <https://www.expresslrs.org/quick-start/receivers/hmep2400/> <https://www.expresslrs.org/software/updating/betaflight-passthrough/>
- **Через WiFi**: ввести приёмник в WiFi (Auto WiFi — не трогать ~60 с без валидных CRSF-кадров; либо из Lua «Enable RX WiFi») → LED быстро мигает → сеть `ExpressLRS RX`, пароль `expresslrs` → `10.0.0.1` → вкладка Update → `firmware.bin.gz`. <https://www.expresslrs.org/quick-start/receivers/updating/> <https://www.expresslrs.org/software/updating/wifi-updating/>
- **Адаптерия для 2.x → 3.x+**: при WiFi-переходе со старого 2.x сначала 2.5.2 (иначе «Not Enough Space»); Repartitioner — **только для TX**; через Passthrough/UART можно сразу на 3.x/4.x. <https://www.expresslrs.org/quick-start/receivers/hmep2400/>

### 5.3 Семантика LED (важно для нашего симптома!)

| LED (одноцветный) | Статус |
|---|---|
| Постоянно горит | Соединён с TX **или bootloader-режим** |
| Двойное мигание с паузой | **Bind-режим** |
| Медленное мигание, 500 мс | Ожидание TX (нет соединения) |
| Тройное мигание с паузой | Соединён, но model mismatch |
| Среднее мигание, 100 мс | Радиочип не обнаружен |
| **Быстрое мигание, 25 мс** | **WiFi-режим (WiFi upgrade mode)** |

Источники: <https://www.expresslrs.org/quick-start/led-status/> и мануал EP1/EP2 <https://cdn.shopify.com/s/files/1/0609/8324/7079/files/EP1_-1.1_1.pdf>. **Вывод: наше «быстрое мигание» с высокой вероятностью — WiFi-режим (приёмник ждёт прошивку), а не bind-режим** (bind — именно двойные вспышки).

### 5.4 Binding Phrase против классического бинда; особенности

- С phrase — автобинд при включении (совпадающая phrase + совместимая версия). Без phrase — классика (3× power cycle + `[Bind]` в Lua); «A Receiver flashed or set with a Binding Phrase WILL NOT initiate Manual Binding mode» (для версий ≤3.3.2; с 3.4.0 можно ввести в bind-режим принудительно). <https://www.expresslrs.org/quick-start/binding/>
- Особенности: (а) некоторые FC тянут RX-пад вниз и «включают» bootloader (постоянный LED) — перепаять на другой UART; (б) EP1/EP2 имеют boot pads (удобно для VRX-backpack); (в) мануал для классического бинда требует, чтобы binding phrase был закомментирован в user_defines. <https://www.expresslrs.org/quick-start/receivers/hmep2400/> <https://www.expresslrs.org/hardware/backpack/esp-backpack/> <https://cdn.shopify.com/s/files/1/0609/8324/7079/files/EP1_-1.1_1.pdf>
- На Mamba F722 приёмник у нас на **UART1**: в Betaflight включить Serial RX на UART1, протокол CRSF (это обязательное условие и для Passthrough-прошивки). <https://www.expresslrs.org/quick-start/receivers/hmep2400/>

---

## 6. Совместимость версий и причины неудачного бинда

### 6.1 Правила совместимости

| Правило | Источник |
|---|---|
| Мажорная версия TX и RX должна совпадать («первое число»); 3.1.2 ↔ 3.0.1 — работает; 3.2.0 ↔ 2.4.0 — не работает ни одним методом | <https://www.expresslrs.org/quick-start/binding/> |
| ELRS 4.x OTA-несовместим с 3.x/2.x/1.x («ExpressLRS major versions are not cross compatible») | <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.0.0> |
| Внутри мажорной ветки минорные совместимы: 4.1.0 «Compatible with all hardware running any ExpressLRS 4.x version»; 3.6.0 «compatible with earlier 3.x versions» | <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.1.0> <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.6.0> |
| SPI-приёмники в Betaflight ≤4.3.1 — только ELRS 2.x; Betaflight ≥4.4 — только 3.x (к нам не относится: EP1/EP2 — UART/CRSF) | <https://www.expresslrs.org/quick-start/binding/> |
| ELRS 4.x не поддерживает STM32-хард (наш ESP-хард подходит) | <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.0.0> |

### 6.2 Почему Bind в elrsV3.lua может не работать

| # | Причина | Признак / решение | Источник |
|---|---|---|---|
| 1 | Мажорные версии TX/RX не совпадают | Не работает вообще ничего; сверить Version Line в Lua (TX) и WebUI/Lua (RX) | <https://www.expresslrs.org/quick-start/binding/> |
| 2 | На RX задан Binding Phrase (версии ≤3.3.2) | Приёмник не входит в bind-режим, `[Bind]` ничего не делает; поставить ≥3.4.0 (3× power cycle вводит в bind даже с UID) или прошить без phrase | <https://www.expresslrs.org/quick-start/binding/> <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> |
| 3 | RX не в bind-режиме | Кнопка `[Bind]` работает только при «двойном мигании» LED; ввести 3× power cycle | <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> <https://www.expresslrs.org/quick-start/binding/> |
| 4 | Скрипт завис на «Loading...» (Bind просто не достучаться) | Модель не на Internal RF = CRSF / Internal Module Type ≠ CRSF; модуль не включён/не питается | <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> <https://www.expresslrs.org/quick-start/transmitters/tx-prep/#rf-protocol> |
| 5 | Несовпадение «скрипт ↔ прошивка модуля» | «V3 Lua for V3.0-flashed modules, V2 Lua for v2.x-flashed modules»; для v4 использовать `elrs.lua` (работает и с 2.x/3.x), удалив `elrsV3.lua`/`.luac` | <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.0.0> <https://github.com/ExpressLRS/ExpressLRS/blob/3.6.4/src/lua/README.md> |
| 6 | Model Match включён, ID модели не совпадает | «Model Mismatch», LED — тройное мигание; выключить Model Match в Lua | <https://www.expresslrs.org/quick-start/binding/> |
| 7 | Баг бинда на 50 Hz packet rate (до 3.6.0) | «Fix not being able to bind when TX on 50Hz packet rate #3291» — обновить до ≥3.6.0 | <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.6.0> |
| 8 | RX в bootloader (FC тянет пад) или RX в WiFi-режиме | Постоянное горение = bootloader; быстрое мигание 25 мс = WiFi (это НЕ bind); переподать питание, проверить UART | <https://www.expresslrs.org/quick-start/receivers/hmep2400/> <https://www.expresslrs.org/quick-start/led-status/> |

---

## 7. Пошаговый план действий

Рекомендуемая связка: **EdgeTX 2.12.6 + внутренний ELRS-модуль 4.1.x + EP1/EP2 4.1.x (одна мажорная ветка + одинаковый Binding Phrase) + Backpack 1.5.9 (необязательно) + `elrs.lua` на SD**.
Альтернатива «консервативная»: 3.6.4 на TX и RX (если потребуется ветка 3.x), но связка должна быть одновородной. Источники версий: <https://github.com/EdgeTX/edgetx/releases> <https://github.com/ExpressLRS/ExpressLRS/releases> <https://github.com/ExpressLRS/Backpack/releases>.

1. **Бэкап SD пульта** (USB → USB Storage → скопировать всё). <https://manual.edgetx.org/installing-and-updating-edgetx/update-from-an-earlier-version-of-edgetx-using-the-bootloader>
2. **Обновить EdgeTX до 2.12.6** через Buddy (buddy.edgetx.org: версия + модель → Flash via USB / Download .bin → `Firmware` на SD → bootloader → Write Firmware). Для TX12 MK2 это также обновляет bootloader (важно для отзывчивости/стабильности). <https://www.expresslrs.org/quick-start/transmitters/rm-internal/> <https://github.com/EdgeTX/edgetx/releases/tag/v2.12.6>
3. **Настройки пульта**: SYS → Hardware → `Internal Module Type` = CRSF (если пункт есть), USB-VCP = `CLI`; SYS → Hardware → `Baudrate` внутреннего модуля (перезагрузка после смены); MDL → Model Setup: **Internal RF = CRSF**, External RF = OFF. <https://www.expresslrs.org/quick-start/transmitters/tx-prep/#rf-protocol> <https://manual.edgetx.org/bw-radios/radio-settings/hardware>
4. **Прошить внутренний модуль** на ELRS 4.1.x через ELRS Configurator (категория `RadioMaster 2.4 GHz` → `RadioMaster TX12 Internal 2.4GHz TX`, метод `EdgeTXPassthrough`, Binding Phrase + регдомен + WiFi-credentials). Требования: USB-VCP=CLI, при подключении — «USB Serial (VCP)», драйверы ST VCP, EdgeTX ≥2.8.0 (у нас теперь 2.12.6). <https://www.expresslrs.org/quick-start/transmitters/rm-internal/>
5. **Прошить EP1/EP2** на ту же мажорную версию (4.1.x) с тем же Binding Phrase: метод `Passthrough` через FC (Mamba F722: Betaflight закрыт, Serial RX = UART1, CRSF, `serialrx_inverted=off`, `serialrx_halfduplex=off`) либо WiFi (если с 2.x — сначала 2.5.2). Таргет `HappyModel EP1/EP2 2.4GHz RX`, файл `firmware.bin.gz`. <https://www.expresslrs.org/quick-start/receivers/hmep2400/> <https://www.expresslrs.org/software/updating/betaflight-passthrough/>
6. **Lua-скрипт**: скачать `elrs.lua` (raw из репо ExpressLRS) в `SD:/Scripts/Tools/`, удалить `elrsV3.lua`/`elrsV3.luac`. <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> <https://github.com/ExpressLRS/ExpressLRS/releases/tag/4.0.0>
7. **Бинд**: со старой phrase — автобинд при включении; без phrase — TX OFF → 3× power cycle RX (LED: двойное мигание) → TX ON → SYS → Tools → `ExpressLRS` → `[Bind]` → LED постоянно горит. Проверка: «C» в правом верхнем углу Lua, Version Line TX и RX. <https://www.expresslrs.org/quick-start/binding/> <https://cdn.shopify.com/s/files/1/0701/8066/7584/files/TX12MKII_A2.0.pdf>
8. **Backpack (опционально)**: обновить до 1.5.9 (Lua → Backpack Options / Enable Backpack WiFi; таргет `RadioMaster TX12 Internal 2.4GHz TX`, прошивка `ESP_TX_Backpack`) — нужен только для VRX/телеметрии/MAVLink-WiFi, не для бинда. <https://github.com/ExpressLRS/Backpack/blob/master/hardware/targets.json> <https://www.expresslrs.org/hardware/backpack/esp-backpack/>
9. **На FC**: Betaflight → Ports: Serial RX на UART1; Receiver: Serial CRSF; проверить, что каналы приходят. <https://www.expresslrs.org/quick-start/receivers/hmep2400/>

### Программная диагностика/прошивка модуля через ETX Passthrough

1. На пульте USB-VCP = CLI; подключить USB, выбрать «USB Serial (VCP)»; на ПК порт — STMicroelectronics VCP.
2. Открыть терминал/скрипт на 420000 (или 115200 для CLI), выполнить последовательность (как в `ETXinitPassthrough.py`):

```
set pulses 0
set rfmod 0 power off
set rfmod 0 bootpin 1
set rfmod 0 power on
set rfmod 0 bootpin 0
serialpassthrough rfmod 0 420000
```

3. Далее с того же порта работать esptool/ELRS Configurator (`--baud 420000 --before no_reset`): например, `esptool.py --passthrough --chip esp8266 --before no_reset chip_id` — ответ чипа означает, что модуль жив и в загрузчике. Прошивка — target `RadioMaster TX12 Internal 2.4GHz TX`, метод EdgeTXPassthrough. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/python/ETXinitPassthrough.py> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/python/binary_flash.py>
4. Диагностические команды EdgeTX CLI: `set rfmod 0 power on|off` (питание модуля), `set rfmod 0 bootpin 0|1` (bootloader), `set pulses 1` (вернуть RC-кадры), `reboot`. Помнить: во время `serialpassthrough` кадры не шлются (это норма), по выходу модуль обесточивается — проверять линк после перезагрузки. <https://github.com/EdgeTX/edgetx/blob/v2.12.6/radio/src/cli.cpp> <https://github.com/EdgeTX/edgetx/blob/main/docs/development/cli-commands.md>

---

## 8. Что проверить на реальном железе (чек-лист непроверенного)

- [ ] **Точные версии прошивок**: EdgeTX (SYS → Version), внутреннего модуля (Lua → Version Line), RX (Lua → Other Devices → RX, либо WebUI `10.0.0.1`), Backpack (Lua → Backpack Options → Version). Заводские версии EdgeTX/ELRS для TX12 MkII в первоисточниках не указаны — **не подтверждено**.
- [ ] **Режим LED приёмника**: отличить «двойное мигание с паузой» (bind) от «быстрого мигания 25 мс» (WiFi) от «постоянного горения» (связь или bootloader). <https://www.expresslrs.org/quick-start/led-status/>
- [ ] **Мажорные версии TX и RX совпадают** (см. §6.1) — при несовпадении бинд невозможен.
- [ ] SYS → Hardware: `Internal Module Type` = CRSF, USB-VCP = CLI; есть ли в меню опция OFF (если есть — EdgeTX старше PR #1957, стоит обновиться).
- [ ] Model Setup текущей модели: Internal RF = CRSF, External RF = OFF; Internal RF Baudrate (после смены — перезагрузка).
- [ ] `elrsV3.lua` заменён на `elrs.lua` в `SD:/Scripts/Tools/`; скрипт не висит на «Loading...»; в заголовке Lua есть Packet Counter и Version Line.
- [ ] В Betaflight (Mamba F722): Serial RX на UART1, протокол CRSF, `serialrx_inverted=off`, `serialrx_halfduplex=off`; приёмник не «втянут» в bootloader падом FC (LED не горит постоянно при выключенном TX).
- [ ] Прошивка модуля через ETX Passthrough воспроизводится по последовательности из §7 (power/bootpin-цикл до `serialpassthrough`); esptool отвечает на `chip_id` на 420000.
- [ ] Binding Phrase одинакова на TX и RX (если используется); иначе — классический бинд по §7 п.7 (только для RX без phrase / ≥3.4.0).
- [ ] WiFi-режим приёмника: сеть `ExpressLRS RX` (пароль `expresslrs`) появляется; WebUI `10.0.0.1` открывается — подтверждает исправность ESP-части RX.
- [ ] После успешного бинда: LED RX горит постоянно, в Lua «C», в Betaflight приходят каналы; проверить failsafe.
- [ ] Регуляторный домен: для EU-версии пульта LBT/CE — прошивки TX и RX должны быть в одном регдомене (модуль EU ограничен 100 мВт). <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>
- [ ] Проверить баг бинда на 50 Hz (если TX/RX на прошивках <3.6.0 — обновить). <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.6.0>

---

Исследование выполнено AI-агентом; перед использованием на железе проверить пункты раздела 8.
