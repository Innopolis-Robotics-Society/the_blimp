# Сеть базовой станции и RF-сосуществование (2,4 ГГц) для флота дирижаблей в помещении

Исследование: Wi-Fi-сеть наземной станции для флота из 2 дирижаблей в зале. Оборудование проекта: **1× Raspberry Pi 5** (базовая станция: bridge + дашборд), **~5× ESP32** (мосты Wi-Fi/MAVLink на бортах, часть — потенциальные ретрансляторы), **1× RadioMaster TX12 MkII** с двумя ELRS-линками 2,4 ГГц (внутренний модуль + TX Backpack), **2× ELRS-приёмника 2,4 ГГц** (EP1/EP2), UWB-локализация 4–8 ГГц.

Все утверждения сопровождены ссылками на первоисточники (datasheets.raspberrypi.com и raspberrypi.com/documentation (включая исходники официальной документации github.com/raspberrypi/documentation и архивные снимки Wayback Machine, где живой сайт недоступен), docs.espressif.com и datasheet Espressif, expresslrs.org и исходники github.com/ExpressLRS, networkmanager.dev, w1.fi, ardupilot.org, mavlink.io, статьи arXiv/IEEE). То, что не найдено в первоисточниках, явно помечено **«не подтверждено»**. Оценки, являющиеся выводом автора исследования из первичных фактов, помечены **«оценка»**. Дата исследования: 2026-11-30.

Смежные материалы в этой же папке: `research-elrs-mavlink-compat.md` (MAVLink поверх ELRS, backpack, порты), `research-esp32-repeater.md` (ретрансляторы на ESP32, ESP-NOW/MESH), `research-multi-vehicle-control.md` (адресация SysID, мульти-аппаратные GCS).

---

## 1. Краткое резюме

1. **Raspberry Pi 5 имеет встроенный Wi-Fi**: «Dual-band 802.11ac Wi-Fi®» + «Bluetooth 5.0 / Bluetooth Low Energy» — прямо указано в Product Brief; официальная документация описывает встроенный модуль «дual-band (2.4 GHz or 5 GHz) 802.11ac Wi-Fi; Bluetooth 5.0 и BLE». Значит, базовая AP на самом RP5 возможна без дополнительного железа. <https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-product-brief.pdf> <https://www.raspberrypi.com/documentation/computers/raspberry-pi-5/> (раздел компонентов; исходник: <https://github.com/raspberrypi/documentation>)
2. **Официально задокументированы два способа поднять AP на Raspberry Pi**: `hostapd` (гайд «Wireless Access Point», варианты routed с dnsmasq и bridged с мостом br0 «Ethernet + wlan0») и NetworkManager (`nmcli dev wifi hotspot`) — NetworkManager является сетевым инструментом по умолчанию с Raspberry Pi OS Bookworm. Для AP нужен либо встроенный Wi-Fi, либо «a suitable USB wireless dongle that supports access point mode». Точных цифр «сколько клиентов держит встроенный Wi-Fi RP5» в первоисточниках **не подтверждено**. <https://www.raspberrypi.com/documentation/computers/configuration.html> (снимок 2023-01-03, разделы «Setting up a Routed/Bridged Wireless Access Point») <https://networkmanager.dev/docs/api/latest/nmcli.html>
3. **«Развести» Wi-Fi и ELRS по каналам нельзя**: ELRS 2,4 ГГц — FHSS по **80 частотам 2400,4–2479,4 МГц**, т.е. по всей ISM-полосе; любые «1/6/11» Wi-Fi лежат внутри этого диапазона. Можно лишь минимизировать эфирное время Wi-Fi (20 МГц, малый duty cycle), выбрать наименее занятый внешними сетями канал и убрать лишние передатчики. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/FHSS/FHSS.cpp>
4. **Прямых измерений сосуществования «Wi-Fi против ELRS» в первоисточниках не найдено — «не подтверждено»**. Ближайшие аналоги (IEEE/arXiv): BLE с адаптивным скачкообразным перебором частот под нагрузкой Wi-Fi не деградирует, пока скачки обходят занятый канал; при принудительной работе на занятом канале задержка вырастает до 11 с. Сети с частотными скачками (IEEE 802.15.4e TSCH) кооперативно сосуществуют с Wi-Fi. Это косвенные, но единственные найденные эмпирические ориентиры. <https://arxiv.org/abs/2611.30774> <https://arxiv.org/abs/1710.10033>
5. **Официальная позиция ExpressLRS по своему же 2,4 ГГц OFDM-трафику** (backpack ESP-NOW поверх Wi-Fi-радио): «this should have a very limited impact on any LoRa signals, as it is modulated via OFDM like a normal WiFi hotspot», и рекомендация «disable Backpack Telemetry to reduce your footprint on the RF noise floor… where there is often contention on the RF spectrum». Практический вывод: весь ненужный 2,4 ГГц-трафик (backpack telemetry, BT, лишние ESP-NOW) на полётах выключать. <https://www.expresslrs.org/software/backpack-telemetry/>
6. **Пропускной способности хватает с большим запасом**: телеметрия MAVLink двух аппаратов — единицы кБ/с (**оценка** по формату MAVLink и частотам сообщений), тогда как лабораторный потолок ESP32 Wi-Fi — UDP ~30 Мбит/с «по воздуху». ELRS-линк при этом несёт лишь ~0,6–4,8 кБ/с (таблица режимов) — то есть Wi-Fi-сеть несёт телеметрию/видео, а ELRS остаётся независимым каналом RC-управления. <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html> <https://www.expresslrs.org/software/mavlink/> <https://mavlink.io/en/guide/serialization.html>
7. **Задержка Wi-Fi управляема, но требует настройки**: при включённом power-save (по умолчанию `WIFI_PS_MIN_MODEM`) задержка приёма данных на ESP32 «может быть равна DTIM-циклу» (сотни мс); для телеметрии/команд рекомендуется `esp_wifi_set_ps(WIFI_PS_NONE)`. При пропадании AP ESP32 **сам не переподключается** — переподключение обязано делать приложение, а при «тишине» beacon-timeout отдаёт только 5 проб и дисконнект. Резерв: независимый от Wi-Fi ELRS-канал + Ethernet RP5↔ноутбук. <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html> <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/station-scenarios.html>

---

## 2. Raspberry Pi 5 и Wi-Fi: факты и варианты AP

### 2.1 Есть ли встроенный Wi-Fi у RP5 — факты

| Утверждение | Источник |
|---|---|
| Raspberry Pi 5: «Dual-band 802.11ac Wi-Fi®», «Bluetooth 5.0 / Bluetooth Low Energy (BLE)» | Product Brief, Raspberry Pi 5, Raspberry Pi Ltd, опубл. ноябрь 2026: <https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-product-brief.pdf> |
| Компонент «Wireless module» RP5: «дual-band (either 2.4 GHz or 5 GHz) 802.11ac Wi-Fi» + «Bluetooth 5.0 and Bluetooth Low Energy (BLE)» | Официальная документация RPi («Raspberry Pi 5 components»): <https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/sbcs/sbc-models.adoc> (рендер: <https://www.raspberrypi.com/documentation/computers/raspberry-pi-5/>) |
| Gigabit Ethernet у RP5 («with PoE+ support (requires separate PoE+ HAT)»), 2× USB 3.0, 2× USB 2.0 | Там же (Product Brief) — база для «Ethernet + внешняя точка доступа» |
| Точный чип Wi-Fi-модуля RP5 (CYW43455 и т.п.) | **не подтверждено** — в Product Brief и документации чип не называется; datasheet RP5 по прямым URL вида `datasheets.raspberrypi.com/rpi5/*-datasheet.pdf` не найден |
| Число Wi-Fi-клиентов в AP-режиме встроенного модуля RP5 | **не подтверждено** — в первоисточниках raspberrypi.com цифры нет (для Pico W документация заявляет «up to four clients», но это другой модуль: <https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/microcontrollers/pico-series/about_pico.adoc>) |
| Реальная пропускная способность Wi-Fi RP5 (iperf и т.п.) | **не подтверждено** — официальных замеров нет; для своих модулей RPi в других документах указывает «802.11ac Wi-Fi (300 Mb/s)» как PHY-порядок (<https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/compute-module/introduction.adoc>); фактические цифры — замерить на месте (раздел 7) |

Важное следствие для нашей схемы: Wi-Fi на RP5 — **двойной (2,4/5 ГГц)**. Клиенты-ESP32 (классические) — только 2,4 ГГц: «802.11b/g/n… 802.11n (2.4 GHz), up to 150 Mbps» <https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf>. Значит, сеть под ESP32-мосты придётся поднимать в 2,4 ГГц (см. раздел 3), а 5 ГГц можно использовать под видео с ноутбука/телефонов, если понадобится.

### 2.2 Варианты поднять AP

**(а) Встроенный Wi-Fi RP5 + hostapd (официальный гайд RPi).** Документация raspberrypi.com содержит полный гайд «Wireless Access Point» (в актуальной версии сайта раздел удалён — на снимке 2026-11-20 его нет; последний найденный полный текст — снимок 2023-01-03; процедура валидна для Raspberry Pi OS Bullseye/эпохи dhcpcd): два варианта — *routed* (hostapd + dnsmasq как DHCP/DNS + iptables) и *bridged* (hostapd + systemd-networkd-мост `br0` из `eth0` + `wlan0`, «The access point software will add the wireless interface wlan0 to the bridge»). Конфиг `/etc/hostapd/hostapd.conf`: `hw_mode=g` (2,4 ГГц), `channel=7` (пример), `wpa=2`, `country_code=GB`. Цитата: «A routed wireless access point can be created using the inbuilt wireless features of the Raspberry Pi 4, Raspberry Pi 3 or Raspberry Pi Zero W, or by using a suitable USB wireless dongle that supports access point mode». <https://www.raspberrypi.com/documentation/computers/configuration.html> (архивный снимок: <http://web.archive.org/web/20230103075626/https://www.raspberrypi.com/documentation/computers/configuration.html>)

**(б) Встроенный Wi-Fi RP5 + NetworkManager (актуально для Bookworm+).** «From Raspberry Pi OS Bookworm onwards, Network Manager is the default network configuration tool» <https://www.raspberrypi.com/documentation/computers/configuration.html>. Официальный man-уал nmcli даёт команду `nmcli dev wifi hotspot` («creates a hotspot profile and connects it. Prints the hotspot password»). <https://networkmanager.dev/docs/api/latest/nmcli.html> Это самый короткий путь «AP одной командой».

**(в) USB Wi-Fi адаптер.** Официальное требование RPi: адаптер «that supports access point mode»; «It is possible that some USB dongles may need slight changes to their settings» <https://www.raspberrypi.com/documentation/computers/configuration.html>. Программно AP обслуживает hostapd, который «supports Linux (Host AP, madwifi, mac80211-based drivers)» <https://w1.fi/hostapd/>. Вывод: выбирать адаптер на **mac80211-драйвере** (семейства ath9k_htc, mt76/rt2800usb и т.п.); конкретные модели и чипсеты с проверенной AP-режимностью под наши ядра — **не подтверждено** (проверять на месте, раздел 7).

**(г) Отдельный роутер/точка доступа + Ethernet к RP5.** Не требует от RP5 радио-ролей вообще: RP5 подключается по Gigabit Ethernet <https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-product-brief.pdf>; официальный «bridged AP»-гайд RPi как раз описывает топологию «Ethernet-сеть + Wi-Fi-клиенты в одном LAN» <https://www.raspberrypi.com/documentation/computers/configuration.html>. Плюсы: вынос антенны, стабильность; минус — дополнительное железо.

**(д) hostapd вручную** — допустимая альтернатива NetworkManager на Bookworm+: «hostapd is a user space daemon for access point and authentication servers. It implements IEEE 802.11 access point management, IEEE 802.1X/WPA/WPA2/WPA3/EAP Authenticators… supports Linux (Host AP, madwifi, mac80211-based drivers)» <https://w1.fi/hostapd/>.

Обязательный нюанс от RPi: на dual-band устройствах «networking is automatically disabled as a safety measure until a Wireless LAN (WLAN) country is set», а «Selecting the correct Wi-Fi regulatory domain is critical because it determines available channels, transmit power…». <https://www.raspberrypi.com/documentation/computers/configuration.html>

### 2.3 Сколько клиентов и какая пропускная способность

- Число клиентов AP на встроенном Wi-Fi RP5 — **не подтверждено** (см. 2.1). Для нашего сценария нагрузка мизерная: 5×ESP32 + backpack + ноутбук ≈ 7 STA; **оценка**: даже самые скромные реализации AP держат такое число, но подтвердить — пункт чек-листа.
- Пропускная способность: официальных замеров RP5-AP нет (**не подтверждено**); порядок величины — PHY «802.11ac (300 Mb/s)» у модулей RPi (<https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/compute-module/introduction.adoc>), реальные UDP-потолки клиентов ESP32 — ~30 Мбит/с (раздел 4). Замерить iperf3 на месте (раздел 7).

---

## 3. Каналы 2,4 ГГц и сосуществование с ELRS

### 3.1 План каналов Wi-Fi 2,4 ГГц

- Непересекающийся набор 20 МГц-каналов 2,4 ГГц — **1/6/11**; в исследовательской литературе это базовая предпосылка: «Those channels where selected to minimize interference from Wi-Fi networks on channels 1, 6, 11» (IEEE 802.15.4e TSCH vs IEEE 802.11 coexistence paper). <https://arxiv.org/abs/1710.10033>
- Конкретные доступные каналы и мощность определяются регуляторным доменом (country code) — см. цитату RPi в 2.2. <https://www.raspberrypi.com/documentation/computers/configuration.html>

### 3.2 Что делает ELRS 2,4 ГГц (факты из первоисточников)

| Факт | Источник |
|---|---|
| Домен 2,4 ГГц (SX128x): `{"ISM2G4" | "CE_LBT", 2400.4 МГц … 2479.4 МГц, 80 частот (freq_count=80), центр 2440 МГц}` — FHSS-таблица на **80 каналов по всей полосе** | Исходники прошивки: <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/FHSS/FHSS.cpp> |
| Паттерн скачков генерируется из seed: `FHSSrandomiseFHSSsequence(seed)`; «the binding phrase is hashed and used to seed the random number generator that determines the frequency hopping pattern. Thus, each binding phrase results in a unique hopping pattern, minimizing the likelihood of collisions with other users» | <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/FHSS/FHSS.cpp> <https://www.expresslrs.org/software/faq/> |
| Последовательность скачков длиной 256 (`FHSS_SEQUENCE_LEN 256`); пример расчёта цикла в документации: «4ms * 4 * 80 * 1.1 = 1.408s for 250Hz» (HOP_COUNT = 80) | <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/FHSS/FHSS.h> <https://www.expresslrs.org/software/user-defines/> |
| Регуляторные домены прошивки: `Regulatory_Domain_ISM_2400`, а для ЕС в прошивке существует домен `Regulatory_Domain_EU_CE_2400` с именем канала «CE_LBT» (т.е. с механизмом listen-before-talk); в пользовательской документации поведение LBT для 2,4 ГГц не описано | <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/FHSS/FHSS.cpp> (документация: <https://www.expresslrs.org/software/user-defines/>) — детали LBT **не подтверждено** |
| Пакетные режимы 2,4 ГГц (от 50 Гц до F1000/K1000), чувствительность −115…−103 dBm, OTA-пакет 8 или 13 Б | <https://www.expresslrs.org/software/mavlink/> |

**Следствие:** ELRS «прыгает» по всем ~79 МГц полосы, поэтому классическое «посадить Wi-Fi на канал 1/6/11, чтобы не мешать ELRS» не работает — каждый Wi-Fi-канал 20 МГц перекрывает ~20 из 80 частот ELRS. Встречное утверждение тоже верно: ELRS-хоп «наезжает» на несущую Wi-Fi лишь в части скачков, а Wi-Fi при телеметрической нагрузке занимает эфир малую долю времени. Количественных оценок этой взаимной деградации для пары «Wi-Fi ↔ ELRS» в первоисточниках **не подтверждено** (см. 3.3).

### 3.3 Что известно о сосуществовании (первоисточники и исследования)

1. **Прямых измерений «ELRS против Wi-Fi» не найдено — не подтверждено** (проверены expresslrs.org, docs.espressif.com, espressif.com, arXiv/IEEE-выдача по запросам «FHSS + coexistence», «frequency hopping + Wi-Fi + interference», «Wi-Fi + 2.4 GHz + coexistence»).
2. **Аналог №1 — BLE (адаптивный скачкообразный перебор, AFH) под нагрузкой Wi-Fi** (замеры на коммерческом ECG-датчике, IEEE JBHI preprint): «Wi-Fi load had no measurable effect while adaptive frequency hopping could avoid the loaded channel. In a stress test, which forced the link onto the loaded channel, the link became the dominant source of delay, adding up to 11 s. The link stayed connected, but a median of 29% of samples… were older than 1 s». Выводы авторов: «a connected link can deliver late data», устройства «should be profiled in situ and monitored based on sample age rather than connection status alone». <https://arxiv.org/abs/2611.30774>
   *Экстраполяция (оценка):* ELRS-хоппер **не адаптивен** — он не «обходит» занятые частоты, поэтому аналогия применима лишь частично: вклад Wi-Fi в потери ELRS пропорционален доле эфирного времени Wi-Fi в 20 МГц-полосе его канала. Отсюда практическое правило: минимизировать duty cycle Wi-Fi и не гнаться за ELRS-«квитанциями» через Wi-Fi-путь.
3. **Аналог №2 — IEEE 802.15.4e TSCH (частотные скачки WSN) и Wi-Fi**: кооперативное сосуществование решается выбором хоп-наборов вдали от каналов Wi-Fi 1/6/11 и измерениями перекрытия спектров; авторы подчёркивают, что ISM 2,4 ГГц «is a very busy populated frequency spectrum… shared among numerous wireless technologies». <https://arxiv.org/abs/1710.10033>
4. **Внутричиповое сосуществование Espressif** (Wi-Fi/BT/802.15.4 на ESP32): «Each chip has only one RF path, shared by these two or three modules. Different modules cannot use the RF path to transmit or receive at the same time. Therefore, time-division multiplexing is used…»; таблицы совместимости, например SOFTAP + BLE Connected = «C1: supported but the performance is unstable». Это про *внутреннее* сосуществование ESP32, но оно важно нам: включённый BT/ESP-NOW на наших бортах делит RF-путь с Wi-Fi. <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/coexist.html>
5. **Комбо-чипы и «coexistence interfaces»**: Wi-Fi/BT/LTE-модули «share components and resources, such as the same antenna or wireless spectrum. Wireless coexistence interfaces enable them to schedule packets without collisions despite shared resources» (IEEE S&P 2022). Подтверждает, что соседние радио в одном устройстве координируются, а *разных* устройств — нет. <https://arxiv.org/abs/2112.05719>
6. **Позиция ExpressLRS по своему OFDM-трафику в 2,4 ГГц** (backpack ESP-NOW telemetry): «transmitted on the 2.4G WiFi band, via ESPNOW (this should have a very limited impact on any LoRa signals, as it is modulated via OFDM like a normal WiFi hotspot)… You may want to disable Backpack Telemetry to reduce your footprint on the RF noise floor when you aren't using it, especially if you are at something like a race day, where there is often contention on the RF spectrum». <https://www.expresslrs.org/software/backpack-telemetry/> То есть команда ELRS прямо рекомендует гасить лишний 2,4 ГГц-трафик при «плотном» эфире.

### 3.4 Практические правила сосуществования (выводы)

1. Канал Wi-Fi выбрать **один** из 1/6/11 (20 МГц, без 40 МГц-режимов) — не потому что это «спасёт» ELRS, а потому что это минимизирует помехи соседним Wi-Fi и собственным повторным передачам (**оценка**); выбор конкретного канала — по результатам сканирования эфира (`nmcli dev wifi list`), наименее занятый. <https://www.raspberrypi.com/documentation/computers/configuration.html>
2. Регуляторный домен (country code) выставить корректно — он определяет каналы и мощность. <https://www.raspberrypi.com/documentation/computers/configuration.html>
3. Выключить всё ненужное в 2,4 ГГц: backpack telemetry = `Off` (прямая рекомендация ELRS), BT на бортах не использовать в полёте (внутренний TDM-конкурент Wi-Fi: <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/coexist.html>), ESP-NOW-мосты включать только как резерв.
4. Антенны ELRS-приёмников и AP разнести физически; конкретные расстояния/ориентации в первоисточниках **не подтверждено** — замерять LQ/RSSI на месте (раздел 7).
5. Мониторить не только LQ ELRS, но и «возраст телеметрии» (по аналогу выводов <https://arxiv.org/abs/2611.30774>): «связь есть» ≠ «данные свежие».

### 3.5 UWB 4–8 ГГц

UWB-локализация 4–8 ГГц (из описания проекта) не пересекается с полосой 2,4 ГГц (2400–2483,5 МГц) — это следует из границ диапазонов; какого-либо взаимного влияния «2,4 ГГц ↔ UWB» ожидать не следует (**оценка**). Возможное пересечение UWB с Wi-Fi **5 ГГц** (часть UWB-каналов лежит в 5–6 ГГц) в первоисточниках не исследовалось — **не подтверждено**; если видео уедет на 5 ГГц, проверить это отдельно.

---

## 4. Бюджет задержек и пропускной способности

### 4.1 Телеметрия MAVLink (расчёт)

Формат: MAVLink 2 — «The minimum packet length is 12 bytes… The maximum packet length is 280 bytes for a signed message that uses the whole payload», payload 0–255 Б. <https://mavlink.io/en/guide/serialization.html>

Оценка нагрузки на одного аппарата (**оценка**, payload-размеры по описаниям сообщений <https://mavlink.io/en/messages/common.html>):

| Сообщение | Payload (полная загрузка полей) | Кадр ≈ payload+12 | Частота | Поток |
|---|---|---|---|---|
| HEARTBEAT | 9 Б | ~21 Б | 1 Гц | ~21 Б/с |
| ATTITUDE | 28 Б (uint32 + 6×float) | ~40 Б | 10–50 Гц | 0,4–2,0 кБ/с |
| GLOBAL_POSITION_INT | ~34 Б | ~46 Б | 5–10 Гц | 0,23–0,46 кБ/с |
| SYS_STATUS + VFR_HUD + прочее | ~50–100 Б | ~60–110 Б | 1–10 Гц | <1 кБ/с |
| Итого на аппарат | | | | **~1–3,5 кБ/с** |
| Оба аппарата + команды/миссии (запас ×2–3) | | | | **~5–15 кБ/с** |

**Вывод (оценка):** телеметрия 2 аппаратов — единицы–десятки кБ/с; это <0,5 % даже от консервативной оценки реальной полосы AP (раздел 4.3). Канал «команды» ещё меньше. Видео — единственный поток, способный занять сеть.

### 4.2 Что может канал ELRS (для сравнения/резерва)

Из официальной таблицы «Throughput per RF Mode» (2,4 ГГц, наши чипсеты SX128x) <https://www.expresslrs.org/software/mavlink/>:

| Packet rate | Downlink (RX→TX) | Uplink (TX→RX, с RC) | Uplink (no RC) |
|---|---|---|---|
| 250Hz | ~590 Б/с | ~300 Б/с | ~595 Б/с |
| 333Hz Full | ~1470 Б/с | ~735 Б/с | ~1475 Б/с |
| F1000 | ~2375 Б/с | ~1190 Б/с | ~2385 Б/с |

Плюс таблица телеметрии ELRS (burst) с тем же порядком величин <https://www.expresslrs.org/info/telem-bandwidth/>. **Вывод:** ELRS (в режиме MAVLink, telem ratio принудительно 1:2) несёт нашу телеметрию «впритык» (сотни Б/с–единицы кБ/с), но не видео — поэтому Wi-Fi-сеть на базе RP5 нужна именно как широкополосный контур.

### 4.3 Wi-Fi-контур: полоса и задержка

- Потолок ESP32 Wi-Fi (замеры Espressif, iperf, «Air In Lab»): UDP RX/TX **30/30 Мбит/с**, TCP RX/TX **20/20 Мбит/с** (в экранной камере до 85/75). <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html> Это верхняя граница одной связи; агрегат через AP RP5 будет ниже — мерить на месте.
- У ESP32 заявлен «802.11n (2.4 GHz), up to 150 Mbps», WMM (QoS). <https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf>
- **Задержка при power-save**: «When Modem-sleep mode is enabled, the delay in receiving Wi-Fi data may be the same as the DTIM cycle (minimum power-saving mode) or the listening interval (maximum power-saving mode)»; по умолчанию `WIFI_PS_MIN_MODEM`; «Disabling it increases power consumption, but minimizes the delay in receiving Wi-Fi data in real time». Интервал маяка AP по умолчанию 100 TU (102,4 мс). <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html> <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/network/esp_wifi.html>
  **Вывод (оценка):** с дефолтным power-save задержка доставки может быть сотни мс — для телеметрии/команд обязательно `esp_wifi_set_ps(WIFI_PS_NONE)` на бортах; однонаправленная задержка при выключенном power-save в комнате — единицы–десятки мс (**оценка, проверить пингом**).
- Видео (**оценка**): поток 720p/30 — ~2–5 Мбит/с на аппарат. Два потока (≈5–10 Мбит/с) укладываются в полосу AP, но доминируют в эфирном времени и в задержке (буферизация). Готовый ориентир: DroneBridge for ESP32 заявляет «High data rates (250kbit ESP-NOW & 11Mbit WiFi mode)». <https://ardupilot.org/copter/docs/common-esp32-telemetry.html> Видео через ELRS невозможно (см. 4.2).

---

## 5. Надёжность и резервирование

### 5.1 Поведение ESP32 при пропадании AP

Из официального руководства ESP-IDF <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/station-scenarios.html>:

- **Beacon timeout**: станция детектирует смерть AP по отсутствию маяков; далее «the station sends 5 probe requests to the AP. If still no probe response or beacon is received from AP, the station disconnects from the AP and raises the event `WIFI_EVENT_STA_DISCONNECTED`».
- **Переподключение — забота приложения**: «It is the application's responsibility to reconnect. The recommended reconnection strategy is to call `esp_wifi_connect()` on receiving event `WIFI_EVENT_STA_DISCONNECTED`».
- При нескольких AP с одинаковым SSID: «The reconnection always select current best APs to connect» (переподключение ≠ бесшовный роуминг).
- Ограничение сканирования: скан во время подключения прерывается (`ESP_ERR_WIFI_STATE`) — учитывать в логике моста.

**Практический вывод (оценка):** в прошивке ESP32-моста обязателен автоматический reconnect + таймаут «данные старше N мс → failsafe-поведение FC» (см. выводы «sample age» из <https://arxiv.org/abs/2611.30774>).

### 5.2 Роуминг между точками

- ESP32 (как STA) поддерживает **802.11r Fast BSS Transition** (`CONFIG_ESP_WIFI_11R_SUPPORT`, для WPA2) и **802.11v WNM** («Network assisted Roaming… useful for both load balancing and in directing poorly connected clients»), с примером `examples/wifi/roaming`. <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/security-and-roaming.html>
- Сторона AP (RP5 с hostapd/NetworkManager) поддержку 802.11r/k/v — **не подтверждено** (в гайдах RPi не описано).
- **Вывод (оценка):** для зала с одним AP роуминг не нужен; при 2 AP — рассчитывать на «грубое» переподключение (beacon timeout + reconnect, секунды), а не на бесшовность; критичный RC-канал при этом идёт мимо Wi-Fi (ELRS).

### 5.3 Резервирование наземной сети

1. **Ethernet RP5 ↔ ноутбук** — встроенный Gigabit Ethernet <https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-product-brief.pdf>; в гайде RPi bridged AP мост `br0` как раз объединяет `eth0` и `wlan0` в один LAN <https://www.raspberrypi.com/documentation/computers/configuration.html>. Дашборд/GCS на ноутбуке остаётся доступным при любом падении Wi-Fi.
2. **ELRS как независимый путь**: RC-управление и (через backpack MAVLink) телеметрия идут в обход Wi-Fi-AP. Схема MAVLink поверх ELRS и UDP-порты backpack описаны в `research-elrs-mavlink-compat.md` (первичные ссылки: <https://www.expresslrs.org/software/mavlink/>, <https://github.com/ExpressLRS/Backpack>).
3. **2 AP**: целесообразно только при недостатке покрытия; оба на **одном** SSID/пароле, но роуминг — «best effort» (5.2). Разносить AP по каналам нельзя — клиенты ESP32 работают на одном канале с AP; два AP на разных каналах = STA будут скакать между сетями (**оценка**). **Вывод (оценка):** для зала сначала один AP + замер покрытия; второй AP/репитер — только если замеры покажут провалы.
4. **Поведение при перезагрузке AP**: beacon timeout → 5 проб → disconnect → reconnect приложением (5.1); восстановление — секунды (**оценка**, замерить).
5. **Резерв телеметрии по ESP-NOW** (DroneBridge): «connectionless and encrypted… While the data rate is reduced to ~250 kbit/s the range is increased up to 1 km… This mode has no limit on how many clients are connected on the autopilot side» <https://ardupilot.org/copter/docs/common-esp32-telemetry.html>; детали топологий — в `research-esp32-repeater.md`.

### 5.4 Поведение ELRS-линков (для полноты картины)

- При разрыве RX по умолчанию уходит в циклический перебор скоростей («it cycles through all available rates waiting for a connection»; ожидание на ставке ≈ `PACKET_INTERVAL * PACKS_PER_HOP * HOP_COUNT * 1.1`), опция `LOCK_ON_FIRST_CONNECTION` фиксирует последнюю ставку для быстрого переподключения. <https://www.expresslrs.org/software/user-defines/>
- Оба ELRS-линка (модуль + backpack) работают в одной полосе 2,4 ГГц с разными FHSS-паттернами (seed = bind phrase) <https://www.expresslrs.org/software/faq/> — их взаимные коллизии минимальны по замыслу, но это же означает два передатчика в полосе: держать мощность TX на необходимом уровне (**оценка**).

---

## 6. Рекомендуемая сетевая схема (RP5 + 5×ESP32)

```
                     ┌──────────────────────────────┐
   ELRS 2.4 GHz      │  RadioMaster TX12 MkII        │
   (RC, FHSS)        │  внутр. модуль + TX Backpack  │
     │               └───────┬──────────────────────┘
     │ RC/CRSF               │ backpack: Wi-Fi STA + MAVLink UDP (14550/14555)
┌────┴─────┐  ELRS RX        │
│ Дирижабль│◄────────────────┘
│ ESP32-мост│── Wi-Fi STA (2.4 GHz, ch 1/6/11) ──┐
└──────────┘                                     │
┌──────────┐  Wi-Fi STA ─────────────────────────┤
│ Дирижабль│                                     ▼
│ ESP32-мост│                     ┌──────────────────────────┐
└──────────┘                     │ Raspberry Pi 5 = Wi-Fi AP │
┌──────────┐  Wi-Fi STA ────────►│ (hostapd / nmcli hotspot) │
│ ESP32 ×3 │  (мосты/ретрансля-  │ мост br0: wlan0 + eth0    │
└──────────┘   торы по ситуации) └──────────┬───────────────┘
                                            │ Gigabit Ethernet
                                            ▼
                                   ┌──────────────────┐
                                   │ Ноутбук GCS/дашборд│
                                   └──────────────────┘
UWB 4–8 GHz: отдельная подсистема, с 2.4 ГГц не пересекается
```

**Роли и параметры:**

1. **RP5 — единственная AP** (звезда): встроенный Wi-Fi, режим AP через NetworkManager (`nmcli dev wifi hotspot`) на Bookworm либо hostapd по гайду RPi; при необходимости проводного LAN — **bridged**-вариант с `br0` (eth0+wlan0). <https://networkmanager.dev/docs/api/latest/nmcli.html> <https://www.raspberrypi.com/documentation/computers/configuration.html>
2. **Канал: один из 1/6/11**, 20 МГц, country code по месту; конкретный канал — по результатам сканирования (наименее занятый внешними сетями). «Разводка» с ELRS невозможна (FHSS по всей полосе, раздел 3) — компенсируем малым duty cycle. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/FHSS/FHSS.cpp> <https://www.raspberrypi.com/documentation/computers/configuration.html>
3. **5×ESP32 — STA** к этой AP (борта: UART↔MAVLink↔Wi-Fi UDP; готовый вариант — DroneBridge for ESP32, UDP 14550/TCP 5760 <https://ardupilot.org/copter/docs/common-esp32-telemetry.html>). В прошивках: `WIFI_PS_NONE`, авто-reconnect на `WIFI_EVENT_STA_DISCONNECTED`, сторож «возраста» телеметрии. <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html> <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/station-scenarios.html>
4. **TX Backpack — STA** к той же AP (MAVLink-телеметрия пульта на GCS), **Telemetry: Off**, кроме случаев, когда ESP-NOW-телеметрия реально нужна (см. прямую рекомендацию ELRS, раздел 3.3/п.6). <https://www.expresslrs.org/software/backpack-telemetry/> <https://www.expresslrs.org/software/mavlink/>
5. **Ноутбук — по Ethernet к RP5** (Gigabit): дашборд/GCS не зависит от Wi-Fi; при желании Wi-Fi 5 Ггц RP5 — отдельная сеть под видео/телефоны, не трогающая 2,4 ГГц-контур ESP32. <https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-product-brief.pdf>
6. **Резерв**: (а) ELRS — независимый канал RC и телеметрии (пульт+backpack); (б) 1–2 ESP32 в режиме репитера/ESP-NOW — только если замеры покажут провалы покрытия (топологии и ограничения — `research-esp32-repeater.md`); (в) второй AP — только при доказанной необходимости, с пониманием «грубого» переподключения (5.2).
7. **Видео** — по возможности не через тот же 2,4 ГГц-контур (5 ГГц или провод); если через Wi-Fi 2,4 — ограничить битрейт (~2–5 Мбит/с на поток, **оценка**) и следить за задержкой. <https://ardupilot.org/copter/docs/common-esp32-telemetry.html>
8. **Мульти-аппаратная адресация** (SysID 1/2, GCS 255) — вне объёма этой работы, см. `research-multi-vehicle-control.md`.

---

## 7. Чек-лист проверок на месте

**AP на RP5**
- [ ] `nmcli dev wifi hotspot` (или hostapd по гайду) поднимается на Bookworm; country code установлен (без него dual-band Wi-Fi блокируется: <https://www.raspberrypi.com/documentation/computers/configuration.html>).
- [ ] Все 5 ESP32 + backpack + ноутбук ассоциируются одновременно (число клиентов встроенного AP RP5 официально **не подтверждено** — проверить фактом).
- [ ] iperf3 RP5↔ESP32 (UDP/TCP): зафиксировать реальную полосу и RTT (официальных цифр для RP5 нет; потолок ESP32 — 30/20 Мбит/с: <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html>).
- [ ] Если используется USB-адаптер: AP-режим реально работает (hostapd + mac80211-драйвер: <https://w1.fi/hostapd/>; официальное требование RPi — «dongle that supports access point mode»).

**RF-сосуществование**
- [ ] Сканирование 2,4 ГГц (`nmcli dev wifi list`, `iw dev wlan0 scan`): выбрать наименее занятый из 1/6/11; зафиксировать внешние сети.
- [ ] Тест LQ/RSSI ELRS при выключенном Wi-Fi vs при полной Wi-Fi-нагрузке (iperf + видео): зафиксировать разницу. Прямых эталонных измерений «ELRS↔Wi-Fi» нет (**не подтверждено**) — наш замер и есть эталон.
- [ ] Backpack Telemetry = `Off` (<https://www.expresslrs.org/software/backpack-telemetry/>); BT на бортах выключен.
- [ ] Антенны ELRS RX и AP разнесены; повторить замер LQ при разных положениях дирижабля в зале.
- [ ] Если видео уходит на 5 ГГц: убедиться, что UWB-локализация не деградирует (совместимость 5 ГГц Wi-Fi и UWB 4–8 ГГц — **не подтверждено**).

**Задержки/полоса**
- [ ] `esp_wifi_set_ps(WIFI_PS_NONE)` на всех бортах; замер one-way latency телеметрии (до power-save задержка может равняться DTIM-циклу: <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html>).
- [ ] «Возраст телеметрии» на дашборде (не только «link up»): см. выводы <https://arxiv.org/abs/2611.30774>.
- [ ] Суммарный трафик телеметрии 2 аппаратов ≈ единицы–десятки кБ/с (расчёт 4.1) — проверить счётчиками; аномальный рост = проблема.

**Надёжность**
- [ ] Выключить AP на 30–60 с в полёте на стенде: ESP32-мосты переподключаются автоматически (обязанность приложения: <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/station-scenarios.html>), время восстановления зафиксировать.
- [ ] Перезагрузка RP5 / обрыв Ethernet: дашборд на ноутбуке доступен, GCS не теряет MAVLink (SysID-потоки).
- [ ] Failsafe FC при пропадании Wi-Fi-телеметрии (параметры GCS failsafe — см. `research-multi-vehicle-control.md`) и при пропадании ELRS (гистерезис/RC failsafe).
- [ ] Резервный путь (ELRS MAVLink через backpack / ESP-NOW) проверен до полётов: <https://www.expresslrs.org/software/mavlink/> <https://ardupilot.org/copter/docs/common-esp32-telemetry.html>.

---

## Источники (сводно)

- Raspberry Pi 5 Product Brief: <https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-product-brief.pdf>
- Официальная документация Raspberry Pi (Configuration/Networking, Wireless Access Point; исходники <https://github.com/raspberrypi/documentation>; AP-гайд доступен на архивном снимке <http://web.archive.org/web/20230103075626/https://www.raspberrypi.com/documentation/computers/configuration.html>): <https://www.raspberrypi.com/documentation/computers/configuration.html>
- NetworkManager nmcli: <https://networkmanager.dev/docs/api/latest/nmcli.html>
- hostapd: <https://w1.fi/hostapd/>
- ExpressLRS: FHSS-исходники <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/FHSS/FHSS.cpp> и <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/FHSS/FHSS.h>; FAQ <https://www.expresslrs.org/software/faq/>; MAVLink/таблицы пропускной способности <https://www.expresslrs.org/software/mavlink/>; телеметрия <https://www.expresslrs.org/info/telem-bandwidth/>; user defines <https://www.expresslrs.org/software/user-defines/>; backpack telemetry <https://www.expresslrs.org/software/backpack-telemetry/>
- Espressif: ESP32 Series Datasheet v4.7 <https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf>; ESP-IDF RF Coexistence <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/coexist.html>; Wi-Fi API (`max_connection`, beacon interval, power save) <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/network/esp_wifi.html>; Wi-Fi driver: throughput/power-save <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html>, station scenarios <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/station-scenarios.html>, security & roaming (802.11r/v) <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/security-and-roaming.html>
- ArduPilot: DroneBridge for ESP32 <https://ardupilot.org/copter/docs/common-esp32-telemetry.html>
- MAVLink: serialization <https://mavlink.io/en/guide/serialization.html>, сообщения <https://mavlink.io/en/messages/common.html>
- IEEE/arXiv: BLE под Wi-Fi-нагрузкой <https://arxiv.org/abs/2611.30774>; TSCH/802.11 коэкзистенция <https://arxiv.org/abs/1710.10033>; coexistence interfaces комбо-чипов <https://arxiv.org/abs/2112.05719>

Исследование выполнено AI-агентом; перед использованием проверить пункты раздела 7.
