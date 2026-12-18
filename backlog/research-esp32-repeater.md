# ESP32 как сеть ретрансляторов для управления дирижаблями

Исследование: топологии Wi-Fi/ESP-NOW на ESP32 (AP, STA, AP+STA, WDS, ESP-WIFI-MESH), готовые прошивки «ESP32 как репитер/NAT-роутер», DroneBridge for ESP32 и мосты MAVLink, надёжность при интерференции с ELRS 2.4 ГГц. Оборудование проекта: 1× RadioMaster TX12 MkII (ELRS 2.4 ГГц + backpack), 2× ELRS RX (EP1/EP2), ~5× ESP32 (мост UWB↔FC по UART + MAVLink 2 по Wi-Fi UDP), 1× Raspberry Pi 5 (базовая станция), UWB-локализация 4–8 ГГц.

Все утверждения сопровождены ссылками на первоисточники (docs.espressif.com, github.com/espressif, github.com/DroneBridge, github.com/martin-ger, ardupilot.org, mavlink.io, github.com/ExpressLRS). То, что не найдено в первоисточниках, явно помечено **«не подтверждено»**. Оценки, являющиеся выводом автора исследования из первичных фактов, помечены **«оценка»**.

---

## 1. Краткое резюме

1. **ESP32 физически не может быть полноценным WDS-мостом**: у него одно полудуплексное радио — «cannot transmit and receive simultaneously. It cannot run a true WDS (4-address 802.11) bridge»; репитерские прошивки делают программную трансляцию MAC на уровне lwIP. Любой репитер на ESP32 — это store-and-forward на одном канале, каждый хоп съедает эфирное время. <https://github.com/martin-ger/esp32_nat_router/tree/esp32_wifi_repeater>
2. **Практическая пропускная способность репитера — 3–15 Мбит/с на весь хоп** (NAT-роутер: «5–15 mbps under reasonable conditions», заявка «15+ Mbps»; L2-мост: «3–10 Mbps» при AP+STA на одном радио). Для MAVLink-телеметрии (единицы–десятки кБ/с) этого более чем достаточно, для видео — нет. <https://github.com/martin-ger/esp32_nat_router> <https://github.com/martin-ger/esp32_nat_router/tree/esp32_wifi_repeater>
3. **ESP-WIFI-MESH (официальный) — дерево с самовосстановлением, но IP живёт только на root-узле**: межузловая пересылка идёт «mesh-пакетами» (raw binary), TCP/IP требуется только на root при выходе во внешнюю сеть. Под UDP-MAVLink «как есть» не подходит — нужен свой транспорт поверх `esp_mesh_send()`. Заявленные цифры: per-hop latency 10–30 мс, восстановление при падении root < 10 с, дочернего узла < 5 с, сборка сети < 60 с (тест: 100 узлов, 6 слоёв, 6 downstream). <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/esp-wifi-mesh.html>
4. **ESP-NOW — самый «быстрый и дальний» канал между ESP32**: до 250 байт (v1.0) / 1470 байт (v2.0) в пакете, до 20 пиров (из них 17 с шифрованием), broadcast без ограничения числа приёмников, задержка «в миллисекундах» (точные цифры в первоисточниках — **не подтверждено**). Режим LR (проприетарный, 250/500 кбит/с) даёт заявленные до 1 км. MAVLink нести можно — это делает DroneBridge for ESP32. <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html> <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html> <https://github.com/DroneBridge/ESP32>
5. **DroneBridge for ESP32 — готовый прошитый мост «UART↔Wi-Fi/ESP-NOW» с MAVLink**: 150 м+ обычный Wi-Fi (11 Мбит/с), до 1 км ESP-NOW/LR (~250 кбит/с), шифрование AES-GCM-256 во всех режимах, GCS подключается по UDP 14550 / TCP 5760. В режиме ESP-NOW «нет лимита на число клиентов — ограничены только ёмкость канала и процессор». **Поддержки репитера/многохоповости DroneBridge не заявляет** (в README и доках о репитерах ничего не найдено). <https://github.com/DroneBridge/ESP32> <https://ardupilot.org/copter/docs/common-esp32-telemetry.html> <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration/esp-now-mode.md>
6. **Всё наше критичное радио (ELRS 2.4 ГГц, Wi-Fi, ESP-NOW) сидит в одной ISM-полосе 2.4 ГГц**; ESP-NOW при этом работает на том же радио и канале, что и Wi-Fi того же чипа. Гарантий сосуществования с внешним ELRS-линком нет (**не подтверждено**): документация Espressif покрывает только внутреннее сосуществование Wi-Fi/BT/Thread через TDM. Практический выход — жёстко развести каналы Wi-Fi от рабочей частоты ELRS и проверять экспериментально. <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/coexist.html> <https://github.com/ExpressLRS/ExpressLRS>
7. **Рекомендуемая топология: «звезда + 1–2 стационарных репитера»** (раздел 6): борта — STA к AP (ESP32-мост на AP+STA или роутер), RP5 — на Ethernet/AP; 1–2 ESP32 — стационарные L2/NAT-репитеры в слабых зонах; ESP-NOW (DroneBridge) — резервный критичный по задержке канал телеметрии/команд; ELRS — основной канал управления. Полноценный mesh и цепочки из 2+ репитеров не рекомендуются.

---

## 2. Топологии Wi-Fi / ESP-NOW: что говорит документация

### 2.1 Базовые Wi-Fi-режимы ESP32

* Режимы: STA, softAP, **AP+STA (WIFI_MODE_APSTA)**, sniffer, NAN. <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html>
* **Ограничение AP+STA**: «ESP devices are limited to only one channel, so when in the soft-AP+station mode, the soft-AP will adjust its channel automatically to be the same as the channel of the station» — то есть AP-интерфейс репитера всегда работает на канале его STA-аплинка; независимого выбора канала нет. <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html>
* Число клиентов softAP задаётся `max_connection` (структура `wifi_ap_config_t`); документация отдельно предупреждает: «soft-AP and ESP-NOW share the same encryption hardware keys, so the max_connection parameter will be affected by CONFIG_ESP_WIFI_ESPNOW_MAX_ENCRYPT_NUM». Жёсткий максимум в доках не найден — **не подтверждено**; на практике прошивка NAT-роутера ограничивает 8 клиентами (5 на ESP32-C3) из-за RAM (~5 КБ на клиента). <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html> <https://github.com/martin-ger/esp32_nat_router>
* **Пропускная способность «в лаборатории» (ESP32, iperf)**: UDP RX/TX ≈ 30/30 Мбит/с, TCP RX/TX ≈ 20/20 Мбит/с «in air», до 65–85 Мбит/с в экранированной камере. Это потолок одной Wi-Fi-связи без репитеров. <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html>
* **Wi-Fi LR (Long Range)**: проприетарный режим `WIFI_PROTOCOL_LR`, скорости `WIFI_PHY_RATE_LORA_250K/500K` — 250/500 кбит/с; требует ESP32 на обоих концах (телефоны/ноутбуки LR не видят). <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html> <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration/wifi-modes.md>
* **Роуминг**: ESP32 STA поддерживает **Fast BSS Transition (802.11r FT)** для WPA2-PSK (только over-the-air, `CONFIG_ESP_WIFI_11R_SUPPORT`); при реконнекте с несколькими AP одного SSID «reconnection always select current best APs». <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/security-and-roaming.html> <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/station-scenarios.html>

### 2.2 ESP-WIFI-MESH (официальный mesh в ESP-IDF)

Источник: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/esp-wifi-mesh.html>

* **Топология — дерево** (не произвольный mesh): узел одновременно STA (один upstream к родителю) и softAP (несколько downstream к детям); узлы-ретрансляторы пересылают чужие пакеты. Размер сети = «макс. слоёв × макс. downstream-соединений», оба параметра настраиваются.
* **Root-узел — единственный шлюз во внешнюю сеть** (к роутеру); TCP/IP-стек требуется только на root. Внутри сети данные ходят «ESP-WIFI-MESH packet» (raw binary или прикладные протоколы). Поддерживается multicast/групповая рассылка.
* **Производительность (замеры Espressif, 100 узлов, 6 слоёв, 6 downstream)**: сборка сети < 60 с; **переходная задержка на хоп (per-hop latency) 10–30 мс**; healing: падение root < 10 с, падение дочернего узла < 5 с. «Throughput depends on packet error rate and hop count» — конкретных цифр пропускной способности **не подтверждено**; пропускная способность root «directly affected by the number of nodes ... and the bandwidth of the router».
* **Failover**: при падении root узлы 2-го слоя проводят новые выборы (избирается узел с лучшим RSSI к роутеру); при падении промежуточного узла дети переподключаются к новому родителю (или «remain idle indefinitely», если кандидатов нет). Если root был «назначен вручную», автоматических выборов при его падении не будет.
* **Ограничения/подводные камни**: при переключении родителя (Parent Node Switching) возможна потеря пакетов (прямое предупреждение в доке); root не переключается автоматически при деградации RSSI (только вручную `esp_mesh_waive_root()`); при подключении к роутеру вся сеть живёт на канале роутера, автоматическое переключение канала роутером деградирует работу mesh (дока рекомендует отключить авто-канал у роутера); нет downstream flow control. Шифрование данных WPA2-PSK, mesh IE — AES.
* **Легаси-библиотека esp-mesh** (отдельный репозиторий `github.com/espressif/esp-mesh`) — по состоянию на момент исследования README возвращал 404, актуальной документации не найдено; используется встроенный в ESP-IDF ESP-WIFI-MESH. Статус легаси-библиотеки — **не подтверждено**.

### 2.3 ESP-NOW

Источники: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html>, <https://github.com/espressif/esp-now/blob/master/User_Guide.md>, <https://github.com/espressif/esp-now>

* **Без IP, connectionless** (vendor action frames): «the first five upper layers in OSI are simplified to one layer ... reduces the delay caused by packet loss under congested network»; «response speed is in milliseconds» (конкретные значения задержек в мс — **не подтверждено**). <https://github.com/espressif/esp-now/blob/master/User_Guide.md>
* **Размер пакета**: v1.0 — до **250 байт** (`ESP_NOW_MAX_DATA_LEN`), v2.0 — до **1470 байт**; v1.0-устройство примет v2.0-пакет ≤ 250 байт (большие — усечёт или отбросит). <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html>
* **Топологии**: unicast, broadcast, «one-to-many and many-to-many»; максимум **20 пиров**, из них **≤ 17 с шифрованием** (по умолчанию 7, `CONFIG_ESP_WIFI_ESPNOW_MAX_ENCRYPT_NUM`); для broadcast-рассылки нужен один добавленный broadcast-пир. Многохоповая ретрансляция заявлена на уровне компонента esp-now («Multi-hop Control ... Hundreds of devices»), но это прикладной компонент, а не «mesh из коробки». <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html> <https://github.com/espressif/esp-now/blob/master/User_Guide.md>
* **Канал**: «the channel must be set as the channel that the local device is on» — ESP-NOW и Wi-Fi одного чипа работают на одном радио/канале; задержки доставки нет: колбэк `send_cb` подтверждает приём **на MAC-уровне**, гарантии доставки приложению нет — дока рекомендует свои ack/ретрансмит/sequence number. <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html>
* **Шифрование**: CCMP (PMK/LMK, AES-128) для unicast; **шифрование multicast не поддерживается**. Прикладной компонент esp-now добавляет AES128-CCM + ECDH поверх payload. <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html> <https://github.com/espressif/esp-now/blob/master/User_Guide.md>
* **Скорость/дальность**: LR-режим — 250/500 кбит/с (см. 2.1); ArduPilot для DroneBridge ESP-NOW указывает «~250 kbit/s» и до 1 км. <https://ardupilot.org/copter/docs/common-esp32-telemetry.html>
* **Комбинация Wi-Fi + ESP-NOW**: компонент esp-now «can work with Wi-Fi and Bluetooth BLE», но на одном чипе это TDM-деление одного радио (см. раздел 5); параллельный Wi-Fi-трафик снижает производительность ESP-NOW и наоборот. <https://github.com/espressif/esp-now/blob/master/User_Guide.md> <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/coexist.html>

### 2.4 Сравнительная таблица топологий

| Топология | Узлы / клиенты | Задержка | Пропускная способность | Failover | Совместимость с MAVLink UDP «как есть» |
|---|---|---|---|---|---|
| **STA → AP (звезда)**, один AP (роутер или ESP32 softAP) | softAP ESP32: до 8 клиентов на практике (5 на C3); роутер — больше | единицы–десятки мс в помещении (**точные цифры — не подтверждено**) | до ~30 Мбит/с UDP / 20 Мбит/с TCP (потолок ESP32, лаборатория) <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html> | реконнект STA после beacon timeout (~6 с неактивности + 5 проб) <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/station-scenarios.html> | да, полностью (UDP 14550) |
| **AP+STA репитер (NAT/L2)** 1 хоп | клиенты делят 8 на репитер | + задержка store-and-forward; точные цифры **не подтверждено** | «5–15 Мбит/с» (NAT) / «3–10 Мбит/с» (L2) на хоп <https://github.com/martin-ger/esp32_nat_router> <https://github.com/martin-ger/esp32_nat_router/tree/esp32_wifi_repeater> | обрыв хопа = обрыв всех клиентов за ним до переподключения | да (L2 — прозрачно, NAT — через NAT) |
| **Цепочка репитеров 2+ хопа** | кратно уменьшается | растёт на каждый хоп | падает примерно вдвое на хоп (каждый hop — повторная передача на том же полудуплексном радио) — **оценка** | каждое звено — отдельная точка отказа | да, но деградация |
| **ESP-WIFI-MESH** | до 100 узлов протестировано (6 слоёв × 6 downstream) <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/esp-wifi-mesh.html> | **10–30 мс на хоп**; сборка < 60 с | «зависит от PER и числа хопов», цифр **не подтверждено** | root < 10 с, дочерний < 5 с (авто-перевыборы/переподключение) | **нет** — межузловой транспорт не IP; нужен свой мост через `esp_mesh_send()` |
| **ESP-NOW unicast/broadcast (звезда)** | 20 пиров (17 шифр.); broadcast — безлимит приёмников | «в миллисекундах», точные цифры **не подтверждено** <https://github.com/espressif/esp-now/blob/master/User_Guide.md> | LR: 250/500 кбит/с; обычные MCS — выше (**цифры не подтверждено**) | обрыв = перезапуск/ретрансмит на прикладном уровне (нет ассоциации — «переключения» нет) | только через свой мост (DroneBridge ESP-NOW — да, но конечная точка GCS тоже должна быть ESP32) |
| **Wi-Fi LR (AP+STA, LR-only)** | как AP/STA, но только ESP32-устройства | **не подтверждено** | 250/500 кбит/с <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html> | как у обычного Wi-Fi | да (через serial-мост DroneBridge, GCS через USB-UART) |
| **DroneBridge ESP-NOW (GND↔AIR)** | «нет лимита на число клиентов; ограничены канал и CPU» <https://ardupilot.org/copter/docs/common-esp32-telemetry.html> | «Reliable, low latency», цифр **не подтверждено** | ~250 кбит/с <https://ardupilot.org/copter/docs/common-esp32-telemetry.html> | connectionless: нет авторизации/переподключения при обрыве (принцип wifibroadcast) <https://dronebridge.gitbook.io/docs/dronebridge-for-raspberry-pi/comparison.md> | да (MAVLink поверх serial↔ESP-NOW), но GCS — через ESP32-мост |

---

## 3. Готовые прошивки «ESP32 как репитер/NAT-роутер»

### 3.1 esp32_nat_router (martin-ger) — <https://github.com/martin-ger/esp32_nat_router>

* NAT-роутер «AP-интерфейс ↔ STA/ETH uplink», опционально WireGuard. Заявка в Key Features: «Full WiFi NAT router with IP forwarding (**15+ Mbps throughput**)».
* **Реалистичная оценка автора проекта**: «Expect something in the range from **5 - 15 mbps** under reasonable conditions» (зависит от сигнала, загрузки канала, чипа, RAM); доп. функции (VPN, ACL, PCAP) добавляют задержки.
* **Клиенты**: максимум одновременно **8 Wi-Fi-клиентов (5 на ESP32-C3)** из-за RAM (~5 КБ на клиента).
* Прошивки для ESP32/C3/C5/C6/S3/WT32-ETH01; есть Web UI, OTA, CLI.
* Спин-оффы того же автора: **Layer 2 WiFi Repeater** (прозрачный L2-мост, тот же IP-сегмент) — <https://github.com/martin-ger/esp32_nat_router/tree/esp32_wifi_repeater>; Ethernet-мост <https://github.com/martin-ger/esp32_eth_wifi_bridge>; наследник ESP8266-репитера <https://github.com/martin-ger/esp_wifi_repeater>.

### 3.2 ESP32 WiFi L2 Repeater (ветка esp32_wifi_repeater) — <https://github.com/martin-ger/esp32_nat_router/tree/esp32_wifi_repeater>

* Прозрачный L2-мост без NAT: клиенты AP живут в подсети uplink (DHCP snooping, Proxy ARP).
* **Ключевая цитата об архитектуре**: «The ESP32 has a single radio that cannot transmit and receive simultaneously. **It cannot run a true WDS (4-address 802.11) bridge.** Instead, it performs software MAC translation at the lwIP netif layer».
* **Пропускная способность**: «With a single shared half-duplex radio serving both AP and STA, expect **3–10 Mbps** under typical conditions».
* Клиенты: 8 (5 на C3); FDB c TTL 600 с; PCAP-стрим в Wireshark.

### 3.3 Выводы по репитерам

* Все готовые решения — одно радио, полудуплекс: **репитер удваивает эфирное время на каждый хоп**; для телеметрии MAVLink (единицы–десятки кБ/с) достаточно 1 хопа с большим запасом, 2 хопа терпимы при малом числе аппаратов, 3+ хопа — не рекомендуются (**оценка** из «3–10 Mbps» и полудуплекса; точные замеры задержек многохоповых цепочек в первоисточниках **не подтверждено**).
* Точных цифр latency для esp32_nat_router/esp32_wifi_repeater в README/вики **не подтверждено** — замерять самостоятельно (раздел 7).

---

## 4. DroneBridge for ESP32 и мосты MAVLink

Источники: <https://github.com/DroneBridge/ESP32>, <https://ardupilot.org/copter/docs/common-esp32-telemetry.html>, <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration/wifi-modes.md>, <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration/esp-now-mode.md>, <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/drone-swarm-control.md>

* **Что это**: готовая прошивка «ESP32 как двунаправленный телеметрийный радио» (UART FC ↔ Wi-Fi / Wi-Fi LR / ESP-NOW / BLE). Поддерживает **MAVLink** (с инъекцией `RADIO_STATUS` для RSSI в GCS), MSP, LTM, прозрачный режим «any payload».
* **Дальность/скорость**: стандартный Wi-Fi — «Up to 150m range», **11 Мбит/с**; ESP-NOW или Wi-Fi LR — «Up to 1km» (обе стороны — ESP32), **~250 кбит/с** (по данным ArduPilot). Шифрование AES-GCM-256 во всех режимах, включая ESP-NOW broadcast.
* **Подключение GCS**: «The ESP will auto-send data to all connected devices via UDP to port **14550**» (QGC подключается автоматически), либо **TCP 5760**; для UDP GCS обязан отправить хотя бы один пакет (например MAVLink heartbeat) — иначе ESP32 не зарегистрирует endpoint. <https://github.com/DroneBridge/ESP32>
* **Мульти-аппаратность**: «This mode has no limit on how many clients are connected on the autopilot side. Only channel capacity and processing capacity limit the number of clients» (про ESP-NOW); проект позиционируется как «Ideal for central drone swarm control». В DLSE-версии: «The number of drones is only limited by the channel capacity and the ESP32s processing power». <https://ardupilot.org/copter/docs/common-esp32-telemetry.html> <https://github.com/DroneBridge/ESP32>
* **Официальная рекомендация проекта по роям** (Drone Swarm Control): Wi-Fi-инфраструктура — «Up to about 200 m», высокая пропускная способность, «link saturation: later onset»; ESP-NOW — «Up to about 1 km», «lower throughput», «earlier onset» насыщения; «If you expect many nodes or higher telemetry volume, WiFi infrastructure mode is usually the better starting point». <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/drone-swarm-control.md>
* **Режимы подключения**: WiFi AP (GCS подключается к ESP32), WiFi Client (ESP32 к роутеру), WiFi AP LR (только ESP32-партнёры; GCS — через USB-UART адаптер), ESP-NOW LR GND/AIR (auto-binding, групповой секрет, Curve25519/ECDH + AES-GCM). <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration/wifi-modes.md> <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration/esp-now-mode.md>
* **Репитер/многохоповость**: в README и доках DroneBridge for ESP32 поддержка репитеров/mesh/многохоповой ретрансляции **не заявлена** (не найдено) — ретрансляцию придётся строить отдельно (AP+STA-репитер из раздела 3 или ESP-NOW-мост вручную).
* **Не путать с DroneBridge for Raspberry Pi** — это wifibroadcast-подход (broadcast-протокол, FEC, без переподключений: «No re-sending of packets re-authorisation on connection loss. This means no guaranteed delivery»), архитектурно другой продукт. <https://dronebridge.gitbook.io/docs/dronebridge-for-raspberry-pi/comparison.md>
* **Другие готовые мосты MAVLink на ESP**: прошивка ArduPilot ESP8266 (телеметрия Wi-Fi AP, GCS по UDP, `SERIAL*_BAUD = 921` рекомендуется) — <https://ardupilot.org/copter/docs/common-esp8266-telemetry.html>. Готовых «ESP-NOW-мостов MAVLink» кроме DroneBridge с поддержкой репитеров найдено не было — **не подтверждено**.

### MAVLink поверх этих каналов (факты mavlink.io)

* Кадр MAVLink v2: 12 байт заголовка + payload до 255 байт; **максимум 280 байт** (подписанный кадр), минимум 12. Значит, типовые телеметрийные сообщения укладываются в 250-байтный пакет ESP-NOW v1, а «тяжёлые» (миссии/параметры с большим payload) потребуют фрагментации или ESP-NOW v2 (1470 байт). <https://mavlink.io/en/guide/serialization.html>
* HEARTBEAT: на RF-ссылках обычно **1 Гц**; система считается потерянной после 4–5 пропущенных — то есть детекция обрыва ~4–5 с на 1 Гц (частоту задаёт интегратор, не спецификация). <https://mavlink.io/en/services/heartbeat.html>
* Несколько аппаратов различаются по `sysid` (1–255) — мульти-аппаратный GCS по одной сети штатен для протокола. <https://mavlink.io/en/guide/serialization.html>

---

## 5. Надёжность и интерференция

* **Общая полоса 2.4 ГГц**: ELRS-линк («2.4 GHz supports ... 1000 Hz»), Wi-Fi ESP32, ESP-NOW и backpack пульта работают в одной ISM-полосе. UWB (4–8 ГГц) — вне этой полосы. <https://github.com/ExpressLRS/ExpressLRS> Конкретные данные по взаимным помехам ELRS↔Wi-Fi в первоисточниках **не подтверждено** (документация Espressif покрывает только внутреннее сосуществование BT/BLE/Thread/Wi-Fi: «Each type of board has only one 2.4 GHz ISM band RF module ... a module cannot receive or transmit data while another module is engaged ... time-division multiplexing»). <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/coexist.html>
* **Wi-Fi + ESP-NOW на одном чипе** — одно радио, один канал (см. 2.3): трафик одного снижает пропускную способность другого; softAP и ESP-NOW делят ключи шифрования (`max_connection` зависит от `CONFIG_ESP_WIFI_ESPNOW_MAX_ENCRYPT_NUM`). <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html>
* **Смежные BSS на одном канале = интерференция и деградация** (доки ESP-WIFI-MESH); автоматическое переключение канала роутером ломает mesh — рекомендуется фиксировать канал вручную. <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/esp-wifi-mesh.html>
* **Время восстановления Wi-Fi-линка STA**: beacon timeout срабатывает после `inactive time` (по умолчанию 6 с), затем 5 probe requests, затем `WIFI_EVENT_STA_DISCONNECTED`; переподключением занимается приложение (рекомендация — `esp_wifi_connect()` на событие). При нескольких AP с одинаковым SSID реконнект выбирает «current best AP». <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/station-scenarios.html> <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html>
* **Роуминг между AP**: ESP32 умеет 802.11r FT (WPA2-PSK, только over-the-air) — быстрый переход между AP с кэшированием ключа; это штатный механизм «переключения между узлами покрытия». <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/security-and-roaming.html>
* **Поведение при обрыве хопа-репитера (NAT/L2)**: клиенты за репитером теряют сеть целиком до переподключения (STA-реконнект на ESP32 клиентов занимает секунды, см. выше); автоматической миграции на другой репитер у «толстых» клиентов нет, если только это не 802.11r-сеть с несколькими AP одного SSID. Время переподключения клиентов за репитером в первоисточниках **не подтверждено**.
* **Поведение ESP-WIFI-MESH при обрыве**: root < 10 с (перевыборы), промежуточный узел < 5 с (переподключение детей); при потере родителя и отсутствии кандидатов узел «remain idle indefinitely»; при Parent Switching возможны потери пакетов. <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/esp-wifi-mesh.html>
* **Потери в MAVLink-канале**: сам MAVLink терпит потери (seq для детекции, heartbeat 4–5 с до «потерян»); критичные команды/ручное управление должны идти через ELRS (или дублироваться), а не через «best effort» Wi-Fi/ESP-NOW (**оценка** по совокупности фактов выше).

---

## 6. Рекомендация для нашего железа (5×ESP32 + RP5 + ELRS)

**Рекомендуемая топология: «звезда вокруг AP + 1–2 стационарных репитера», с ESP-NOW как резервным каналом.**

1. **Основная сеть — Wi-Fi «звезда»**: стационарный AP (роутер с Ethernet к RP5 — предпочтительно; либо один ESP32 в режиме softAP, если хватит 8 клиентов). Бортовые ESP32 — **STA** (DroneBridge for ESP32 в режиме WiFi Client, либо наш мост «UART↔UDP»). RP5 подключается по Ethernet к AP: это снимает один Wi-Fi-хоп с базовой станции.
   * Почему: максимальная пропускная способность и наименьшая задержка без многохоповости; MAVLink UDP работает «как есть» (UDP 14550 / TCP 5760); мульти-аппаратность штатна (sysid, «no limit ... only channel capacity» для DroneBridge).
2. **Покрытие зала — 1–2 стационарных ESP32-репитера** (из оставшихся) в слабозонных местах: прошивка **esp32_wifi_repeater (L2)** — предпочтительнее NAT (прозрачность, один IP-сегмент, RP5 видит борта напрямую), либо esp32_nat_router при несовместимости. Планировать **не более 1 хопа на аппарат**; цепочки из 2+ репитеров не использовать (полудуплекс: ~3–10 Мбит/с на хоп, рост задержки, каскадные точки отказа — **оценка**).
3. **Критичный по задержке канал — не Wi-Fi**: ручное управление и RC — через **ELRS 2.4 ГГц** (штатно), телеметрия/команды низкой критичности — Wi-Fi. Для команд с жёсткой задержкой/резерва — **ESP-NOW** (DroneBridge ESP-NOW LR или наш лёгкий протокол на `esp_now_send`): connectionless, «миллисекунды», не зависит от ассоциаций/роутера; обе конечные точки — ESP32, значит наземная сторона — один из ESP32, подключённый к RP5 по UART/USB (GCS-часть «через ESP32»).
4. **Почему не ESP-WIFI-MESH**: несовместим с «UDP как есть» (IP только на root), построение < 60 с и per-hop 10–30 мс не дают преимуществ перед звездой на 5 узлов, а failover < 10 с хуже, чем у прямого STA-реконнекта к стационарному AP. Оставляем как вариант «B» для эксперимента с автономной сборкой сети без инфраструктуры.
5. **Каналы**: зафиксировать канал Wi-Fi вручную (не «auto»), выбрать его с учётом рабочей частоты ELRS-линка и UWB не мешает (4–8 ГГц); ESP-NOW на бортах — на том же канале (иначе не работает с Wi-Fi того же чипа). <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/esp-wifi-mesh.html>
6. **Оценка бюджета** (из 5 ESP32): 2 бортовых моста (UWB+MAVLink) на дирижаблях, 1 — наземный ESP-NOW/Wi-Fi-приёмник у RP5 (резерв), 1–2 — стационарные репитеры; при полётах «по одному» репитер(ы) можно временно отдавать бортам.

**Ожидаемые показатели (оценка по первоисточникам)**: телеметрия MAVLink (~10–50 кБ/с на аппарат) — запас по пропускной способности в 10–100× даже через один репитер; задержка «борт→RP5» напрямую — единицы–десятки мс (**не подтверждено — замерить**), через 1 репитер — вдвое больше эфирного времени + пересылка; ESP-NOW — «миллисекунды» при 250 кбит/с; детекция обрыва MAVLink — 4–5 с (heartbeat 1 Гц).

---

## 7. Что проверить экспериментально (чек-лист)

1. **Задержка и потери MAVLink UDP** «борт ESP32 → RP5» при прямом подключении к AP: RTT, jitter, % потерь при телеметрии 4–10 Гц на аппарат (цифры задержек в первоисточниках **не подтверждено**).
2. **То же через 1 ESP32-репитер** (esp32_wifi_repeater L2 и/или esp32_nat_router): прирост задержки, потери, реальная пропускная способность (сверить с заявленными «3–10»/«5–15 Мбит/с»).
3. **2 хопа подряд** — терпимо ли для телеметрии; если RTT > 100 мс или потери > 5% — отказаться от каскадов (**оценка** порога).
4. **Обрыв репитера на лету**: время восстановления UDP-потока на QGC/RP5, поведение FC (heartbeat timeout), необходимость ручного переподключения GCS.
5. **Переключение STA между AP одного SSID** (если поставим 2 AP + 802.11r): работает ли `CONFIG_ESP_WIFI_11R_SUPPORT`, время хендовера, не рвётся ли MAVLink-сессия.
6. **Интерференция ELRS 2.4 ГГц ↔ Wi-Fi/ESP-NOW**: замер RSSI/потерь ELRS-линка при активном Wi-Fi-трафике и наоборот; подбор фиксированного канала Wi-Fi вдали от рабочей частоты ELRS (гарантий совместимости в первоисточниках нет).
7. **ESP-NOW на практике**: задержка (одиночный пакет, эхо), поведение при 2+ бортах (общий канал), потеря пакетов без ack (нужен ли свой ack/ретрансмит — по докам ESP-NOW: да), совместная работа ESP-NOW + Wi-Fi STA на одном чипе.
8. **DroneBridge for ESP32 end-to-end**: прошивка бортовых и наземного ESP32, UDP 14550 к QGC, инъекция `RADIO_STATUS`/RSSI, режимы WiFi Client и ESP-NOW LR, число одновременных аппаратов до деградации.
9. **MAVLink-пакеты > 250 байт** при работе через ESP-NOW v1 (миссии/параметры) — нужна ли фрагментация; проверить на ESP-NOW v2 (1470 байт), если прошивки поддерживают.
10. **Нагрузка AP**: 2+ аппарата + RP5 + (опционально) планшет GCS на одном AP — стабильность UDP, не упираемся ли в 8 клиентов/лимиты RAM.
11. **Питание/антенны ESP32 в режиме репитера AP+STA**: просадки напряжения и нагрев на реальном железе (влияют на RSSI/стабильность).
12. **Время сборки/восстановления сети** при включении репитеров и бортов в разном порядке (для варианта с ESP-WIFI-MESH — сверить с «< 60 с / < 10 с»).

---

## Источники

* ESP-WIFI-MESH (ESP-IDF API Guide): <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/esp-wifi-mesh.html>
* ESP-NOW API (ESP-IDF): <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html>
* esp_wifi API (ESP-IDF, LR-режимы, max_connection, timeouts): <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html>
* Wi-Fi Driver Guide: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/index.html>; Throughput: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html>; Beacon timeout/Reconnect: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/station-scenarios.html>; 802.11r FT: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/security-and-roaming.html>
* RF Coexistence (ESP-IDF): <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/coexist.html>
* esp-now (компонент Espressif): <https://github.com/espressif/esp-now>, User Guide: <https://github.com/espressif/esp-now/blob/master/User_Guide.md>
* esp32_nat_router: <https://github.com/martin-ger/esp32_nat_router>; L2 repeater: <https://github.com/martin-ger/esp32_nat_router/tree/esp32_wifi_repeater>
* DroneBridge for ESP32: <https://github.com/DroneBridge/ESP32>; доки: <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration/wifi-modes.md>, <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration/esp-now-mode.md>, <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/drone-swarm-control.md>, <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/developer-and-api-documentation/esp-now-protocol.md>; сравнение с RPi-версией: <https://dronebridge.gitbook.io/docs/dronebridge-for-raspberry-pi/comparison.md>
* ArduPilot wiki, DroneBridge for ESP32: <https://ardupilot.org/copter/docs/common-esp32-telemetry.html>; ESP8266 wifi telemetry: <https://ardupilot.org/copter/docs/common-esp8266-telemetry.html>
* MAVLink serialization: <https://mavlink.io/en/guide/serialization.html>; Heartbeat: <https://mavlink.io/en/services/heartbeat.html>
* ExpressLRS (2.4 ГГц, 1000 Гц): <https://github.com/ExpressLRS/ExpressLRS>

---

Исследование выполнено AI-агентом; перед использованием проверить пункты раздела 7.
