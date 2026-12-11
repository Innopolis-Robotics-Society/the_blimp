# Разбор полётов по blimpnet + ресерч «скорость и транспорты»

Дата: 2026-12-07. Материалы: `firmware/docs/p2p-network.md` (спека v0),
`backlog/report-esp-blimpnet-bringup.md` (дневник сессии 2026-12-03),
`firmware/docs/handoffs/handoff-blimp-2026-12-07.md` (§4/§8), код
`firmware/src/core/net/`, `firmware/esp/`, `firmware/tools/blimpnet/`,
ранние исследования `research-esp32-repeater.md`, `research-elrs-mavlink-compat.md`,
`research-ground-network.md`, `roadmap.md`. Замеры стенда (rtt 3–5 мс, потеря
соседа 0.41 с, поведение OTA) приняты как факт и НЕ перепроверялись.

Внешние источники — только первоисточники (docs.espressif.com, rfc-editor.org,
официальные репозитории/доки проектов, даташиты производителей). Всё, что не
найдено в первоисточниках, помечено **«не подтверждено»**. Оценки-выводы автора
помечены **«оценка»**.

---

## 1. Краткое резюме

1. **Архитектура v0 была правильной для масштаба 5–10 узлов**: flood+TTL с
   дедупликацией, опциональный ACK по типам сообщений, фрагментация и golden-
   тесты C++↔Python дали рабочую сеть за одну итерацию; все найденные баги
   были в «окружающей железе» (инициализация, UART-консоль, DTR/RTS, seq после
   ребута), а не в протокольной логике.
2. **Главная незакрытая проблема — OTA-баг: при встречном трафике теряются
   служебные кадры обратного пути (ACK/статусы), тогда как поток данных в
   прямом направлении жив.** Это системная цена полудуплексного радио и
   отсутствия TX-дисциплины; stop-and-wait поверх такого канала ненадёжен —
   подтверждено стендом (поочерёдная схема висла на ~9-м обмене, окно/батч —
   работает).
3. **Рабочий обход найден и уже в дереве**: оконная передача (kWindow=4) с
   подтверждением по прикладному прогрессу приёмника («written») и повтором
   неподтверждённых чанков — это по сути selective-repeat с cumulative-ACK на
   прикладном уровне. Это совпадает с индустриальной практикой (TCP SACK,
   компонент esp-now с его ACK/resend).
4. **Потолок скорости сейчас — не радио, а шлюз**: обратный путь идёт через
   консольный мост на 115200 бод, а радио ESP-NOW на v2 несёт кадры 253 Б
   одним пакетом (запас до 1470 Б). Снятие моста (UART1 шлюза 921600 как
   полноценный blimpnet-порт) + увеличение чанков — самые дешёвые ступени
   скорости.
5. **Для скорости важна эффективность байтов и агрегация**: у нас 13 Б
   заголовка на 240 Б payload (эффективность до 95%), но каждый need_ack-кадр
   порождает отдельный кадр ACK в эфире полудуплексного канала. Индустрия
   решает это piggyback'ом (ACK-with-payload у nRF24 ESB), окнами (TCP/TSCH)
   и сжатием/диффами (Android OTA: bsdiff/puffdiff).
6. **Транспортная абстракция (`net_transport.hpp`) уже прошла точку расширения**:
   интерфейс `transmit(frame,len)->bool` не несёт MTU, очереди, событий канала
   и приоритетов; приём вообще идёт мимо интерфейса (колбэки в роутер), а мост
   зацеплен за конкретный транспорт. Для второго/третьего транспорта (UDP для
   bulk, LR для дальности) контракт надо расширить — это разовая работа,
   открывающая всю линейку кандидатов из §3.2.
7. **Отдельная коррекция задания**: Thread/OpenThread **НЕ работает на
   ESP32-S3** — у S3 нет радио IEEE 802.15.4 (даташит: Wi-Fi b/g/n + BLE 5;
   OpenThread в ESP-IDF — только чипы с 15.4: ESP32-H2/C6/C5). Кандидат в
   транспорты с оговоркой «нужен внешний RCP-чип» (см. §3.2, T7).

---

## 2. Разбор полётов (по нашим материалам)

### 2.1 Хронология и проектные решения

**Проектирование v0** (`firmware/docs/p2p-network.md`):
- **Flood+TTL вместо маршрутизации** — осознанный выбор: «для сети из 5–10
  узлов это надёжнее и проще таблиц маршрутов; next-hop маршрутизация — v1».
  Плюс сквозность цепочек «RP5 → ESP → ESP → FC → ELRS RX» без построения
  таблиц: роутер обязан перекидывать кадры между транспортами по тем же
  правилам (ttl, дедуп).
- **ACK опциональный, по типам** (COMMAND/RPC/FILE_CHUNK — need_ack;
  TELEMETRY/LOG/HELLO — best-effort): не вся телеметрия заслуживает ретрансмита.
- **Дедуп `(src, seq)` с исключением для need_ack-дубликатов**: повтор — это
  ретрансмиссия, его надо форвардить и пере-ACK'ать, иначе потеря на
  промежуточном звене ломает end-to-end доставку. Это было тонкое и верное
  решение.
- **Фрагментация** (сообщения до 1024 Б, ≤5 фрагментов, каждый со своим seq и
  ACK) — «одно фрагментированное сообщение каждого типа от каждого src в
  полёте» — осознанное v0-ограничение.
- **Осознанные дыры v0**: без аутентификации (любой может RPC), случайный
  старт seq после ребута (обход коллизий в дедуп-кеше), QoS/time sync — в v1.

**Bring-up 2026-12-03** (`report-esp-blimpnet-bringup.md`): прошивка узла на
ESP-IDF, роутер поверх ESP-NOW + UART↔FC, консоль, стенд 2×ESP32-S3.
Замеры: rtt PING/PONG 3–5 мс; HELLO/таблица соседей; потеря соседа 0.41 с
(после тюнинга HELLO 200 мс / протухание 400 мс), возврат в сеть ~0.2 с;
ESP-NOW **v2** (max payload 1470 Б — наши кадры 253 Б проходят целиком).
Далее — RPC-удалённая консоль через шлюз, дашборд всей цепи по HELLO-
таблицам, e2e «дашборд → шлюз → узел».

**Сессия 2026-12-07** (`handoff-blimp-2026-12-07.md`): каналы (CHANNEL_SWITCH),
RPC, OTA (FILE_START/CHUNK/END), два полных code-review; незакрытый OTA-баг и
его обходное решение (окно + прогресс — уже в рабочем дереве
`tools/fleet/ota.py`, см. §2.3).

### 2.2 Баги и корневые причины

| # | Баг | Корневая причина | Статус |
|---|---|---|---|
| 1 | Крэш-луп на старте (LoadProhibited) | колбэки транспортов вызывались с контекстом `nullptr` — роутер создавался после транспортов (порядок инициализации) | исправлено |
| 2 | Узел «ресетился» при каждом подключении инструментов | ловушка DTR/RTS: safeio открывал порт с dtr=False,rts=False, а на схеме автосброса наших плат оба опущенных дёргают EN | исправлено (оба подняты) |
| 3 | ESP зависала/выпадала из сети при бинарном потоке по COM | консольный TX IDF (uart_vfs) — busy-poll без yield + эхо мусора (выход ≈1.5× вход) → 100% CPU консоли → task watchdog | исправлено (UART-драйвер с буфером, фильтр мусора, троттлинг) |
| 4 | Сосед «терялся» за 15 с | таймаут протухания 15 с при HELLO раз в 5 с | исправлено (400/200 мс; замер 0.41 с) |
| 5 | После ребута узел «невидим»: его HELLO падали как дубликаты | seq стартовал с 0 и коллидировал со старыми `(src,seq)` в дедуп-кешах соседей | исправлено (`NetConfig::seq_start`, `esp_random()`) |
| 6 | sdkconfig «липкий»: правка дефолтов Kconfig не применяется | сгенерированные значения не пересоздаются | зафиксировано в ловушках |
| 7 | **OTA: обратный путь глохнет после ~9 обменов (~2 КБ)** | **не закрыто** — см. ниже | обход: окно+прогресс |
| 8 | OTA: статусы-«спам» забивали очередь | need_ack на OTA-ответах заполнял `kMaxPending=8` и душил эфир | исправлено |
| 9 | OTA: «тишина» срабатывала сразу | `g_last_activity_ms` не стартовал при FILE_START | исправлено |
| 10 | Мост на шлюзе рвал кадры UART и падал по стеку | fwrite кусками + переполнение стека `blimp_console` | исправлено (Parser, статические буферы, стек 8 КБ) |

### 2.3 OTA-баг: что доказано, что гипотеза

**Доказано (факты стенда, не перепроверялись):**
- Прямой поток PC→цель доходит целиком; глохнет именно обратный
  (статусы/прогресс/ACK) после ~9 обменов (~2 КБ; последний замер
  `confirmed=2115 Б`, тишина 12 с).
- При отправке батчем (12–16 чанков) данные доходят все, обратно теряется
  0–1 кадр из 16; **stop-and-wait («отправь-жди») виснет стабильно на ~9-м
  обмене**.
- Клиентский поток в момент замирания жив (кадры идут); не seq/дедуп
  (свежие seq — та же картина), не данные (мусор = образ).
- Отдельно доказано и исправлено: need_ack-статусы забивали `kMaxPending`
  (баг №8) — **механизм «очередь надёжности → душит эфир → потеря
  обратного пути» на этом стенде уже однажды реализовался**.

**Гипотезы (ранжированы, не подтверждены):**
- **H1. Теряются служебные кадры обратного пути при встречном трафике** (ACK
  и прогресс — маленькие кадры «назад», пока шлюз форвардит 252-байтные чанки
  «вперёд»). Полудуплекс: передача шлюза мешает приёму от цели, и наоборот.
  Совпадает с наблюдением «данные доходят надёжно, ACK — нет» (зафиксировано в
  докстринге `tools/fleet/ota.py`).
- **H2. `esp_now_send` из колбэка приёма (WiFi-задача)**: по первоисточнику
  esp_now.h `ESP_ERR_ESPNOW_NO_MEM` — «out of memory, …delay a while before
  sending the next data» — внутренняя очередь TX конечна; наш
  `EspNowTransport::transmit()` при отказе лишь инкрементирует `tx_fail`, а
  `Router::send()` **игнорирует результат `transmit()`** (кадр живёт в pending
  до ретрансмита через 500 мс). ACK при этом шлётся из того же контекста
  приёма и не ретранслируется вовсе.
- **H3. Зависание обратного пути в мосте шлюза**: колбэк приёма пишет
  обратный поток через fwrite в stdout консоли (UART 115200) из WiFi-задачи —
  при конкуренции с логами/консолью возможен backpressure в радио-задачу.
- **H4. Корреляция «~9-й обмен» ↔ `kMaxPending=8`**: если ACK теряются,
  pending-слоты шлюза/клиента исчерпываются на 8-м кадре, и send() c
  need_ack возвращает отказ («виснет»). Проверить логированием
  `free_pending()/send_failed/tx_fail` — см. чек-лист §5.

**Уроки (доказано):**
- **Golden-векторы C++↔Python** (`test_net_golden.cpp` == `test_golden.py`) —
  зеркало протокола не расходилось ни разу; это окупилось сразу (база/флот
  работает с теми же кадрами).
- **In-memory транспорт** (`net_mem.hpp`/`memnet.py`) — многоузловые сценарии
  без железа; все сетевые баги, которые ловились тестами, не доехали до стенда.
- **HELLO-таблицы соседей** — дашборд «видит всю цепь» без единой строчки
  интеграционного кода (новые узлы сами всплывают).
- **Надёжность не везде, а по типам** — верно; но «включить need_ack на всём»
  — ловушка (баг №8: очередь надёжности душит эфир). Нужна TX-дисциплина и
  приоритеты (см. §4).
- **Стендовые ловушки железа** (DTR/RTS, busy-poll TX, липкий sdkconfig,
  перестановка портов) — все три «странности» были железом/окружением, а не
  протоколом; их стоит держать в чек-листе стенда (§5).

**Уроки (гипотеза):**
- Полудуплексный канал требует **осознанного планирования встречного
  трафика**: паттерн «окно + прикладной прогресс + повтор неизвестного»
  устойчивее «отправь-жди» — это подозрение стенда, и оно совпадает с
  практикой TCP SACK / компонента esp-now (см. §3.1.2).

---

## 3. Ресерч

### 3.1 Максимизация скорости передачи данных

#### 3.1.1 ESP-NOW на пределе

**Размеры и лимиты (первично):**
- v1.0 — до **250 Б** payload (`ESP_NOW_MAX_IE_DATA_LEN`), v2.0 — до **1470 Б**
  (`ESP_NOW_MAX_DATA_LEN_V2`); v2-устройство принимает оба, v1-устройство
  принимает v2-пакеты только ≤250 Б.
  <https://github.com/espressif/esp-idf/blob/release/v5.5/components/esp_wifi/include/esp_now.h>
  <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html>
- До **20 пиров** (`ESP_NOW_MAX_TOTAL_PEER_NUM`), из них с шифрованием —
  ограниченное число (`ESP_NOW_MAX_ENCRYPT_PEER_NUM` в v5.5 — 6; в доках IDF —
  настраивается `CONFIG_ESP_WIFI_ESPNOW_MAX_ENCRYPT_NUM`, по умолчанию 7,
  максимум 17). Broadcast — один добавленный broadcast-пир, приёмников
  без лимита. Там же: буфер `esp_now_send` действителен только на время
  вызова.
  <https://github.com/espressif/esp-idf/blob/release/v5.5/components/esp_wifi/include/esp_now.h>
- **Конечная очередь TX**: `esp_now_send` возвращает
  `ESP_ERR_ESPNOW_NO_MEM` — «out of memory, when this happens, **you can
  delay a while before sending the next data**» (это подтверждает гипотезу H2
  нашего OTA-бага). `send_cb` подтверждает доставку **на MAC-уровне**,
  гарантии приложению нет — дока прямо рекомендует свой ack/ретрансмит/seq
  (у нас это blimpnet ACK — правильно).
  <https://github.com/espressif/esp-idf/blob/release/v5.5/components/esp_wifi/include/esp_now.h>
  <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html>

**Реальные замеры throughput «в поле»**: в первоисточниках Espressif **не
подтверждено** (дока ограничивается «response speed is in milliseconds»).
Имеющиеся ориентиры:
- DroneBridge for ESP32 (ESP-NOW-режим) — **~250 кбит/с** и до ~1 км по
  данным ArduPilot-вики (официальная документация проекта ArduPilot):
  <https://ardupilot.org/copter/docs/common-esp32-telemetry.html>; сам проект
  пишет, что ESP-NOW-режим «lower throughput», насыщение «earlier onset», чем
  у Wi-Fi-инфраструктуры, и рекомендует Wi-Fi при большом числе узлов/трафика:
  <https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/drone-swarm-control.md>.
- Режим **Wi-Fi LR** — 250/500 кбит/с, обе стороны — ESP32:
  <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html>.
- Потолок одной Wi-Fi-связи ESP32 (iperf, лаборатория «Air In Lab» / экранная
  камера): UDP 30/30 Мбит/с (85/75 в камере), TCP 20/20 (65/75). Это верхняя
  граница; наша задача — доли процента от неё.
  <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html>

**WiFi-coexistence**: одно полудуплексное радио на чип, Wi-Fi/BT/802.15.4
делят его TDM-ом с приоритетами; «a module cannot receive or transmit data
while another module is engaged». ESP-NOW работает на том же радио/канале, что
и Wi-Fi того же чипа. **Количественные потери ESP-NOW при активном Wi-Fi в
первоисточниках не подтверждено** — мерить (§5).
<https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/coexist.html>

**Оптимальные стратегии отправки (по вендор-практике):**
- Компонент Espressif **esp-now** (прикладной уровень поверх радио) реализует
  надёжную доставку своим ACK-типом (`ESPNOW_DATA_TYPE_ACK` — «for reliable
  data transmission»), ретрансмит (`send_retry_num`, дефолт **10**), форвард с
  TTL (`ESPNOW_RETRANSMIT_MAX_COUNT/FORWARD_MAX_COUNT`), очередь пакетов
  (`qsize`; дока предупреждает: кадр «на обработку» и «на форвард» занимают по
  слоту — при форвардинге держать ≥2) и **таймаут-семафор ожидания**
  (`send_max_timeout`, 3000 мс). Это готовый образец «надёжности поверх
  ESP-NOW».
  <https://github.com/espressif/esp-now/blob/master/src/espnow/include/espnow.h>
- OTA того же компонента: чанки фиксированного размера, **возобновление с
  места обрыва**, запрос недостающих пакетов приёмником (progress-массивы),
  «50 devices can be upgraded in 3 minutes» (заявка проекта).
  <https://github.com/espressif/esp-now/blob/master/User_Guide.md>
  <https://github.com/espressif/esp-now/blob/master/src/ota/espnow_ota_initiator.c>
- Для замеров в esp-now есть **cmd_iperf** (готовый инструмент throughput):
  <https://github.com/espressif/esp-now/blob/master/src/debug/src/commands/cmd_iperf.c>.
- Burst/агрегация/интервалы: количественных рекомендаций Espressif **не
  подтверждено**; наш стенд сам показал, что батч 12–16 кадров надёжнее
  строгого поочерёдного режима (§2.3).

#### 3.1.2 Надёжность поверх полудуплексного радио

- **Stop-and-wait vs окна/SACK**: классическая проблема кумулятивных ACK —
  отправитель «не может отличить потерю данных от потери ACK» и делает
  спурные ретрансмиты; SACK «combined with a reasonable retransmission policy»
  позволяет ретранслировать **только недостающее**. Это точное описание
  нашего OTA-симптома («данные доходят, ACK — нет»).
  <https://www.rfc-editor.org/rfc/rfc2018>. Оконная передача и ограничение
  «bytes in flight» — TCP: <https://www.rfc-editor.org/rfc/rfc9293>.
- **TSCH (IEEE 802.15.4e)**: планируемые TX/RX-слоты вместо contention —
  встречный трафик не коллайдит по построению («scheduled (transmit or
  receive) cell»), channel hopping даёт «ultra-high reliability»:
  <https://www.rfc-editor.org/rfc/rfc7554>; минимальное расписание 6TiSCH
  (TX/RX-ячейки, shared cells): <https://www.rfc-editor.org/rfc/rfc8180>;
  архитектура с трафик-классами/приоритетами на слотах:
  <https://www.rfc-editor.org/rfc/rfc9030>. **Идея для нас**: не полный TSCH
  (нет синхронизации времени в v0), а «эстафета» в окне: слот-подобное чередование
  направлений внутри окна передачи.
- **ACK-suppression / piggyback**: аппаратный образец — nRF24 Enhanced
  ShockBurst: auto-ack с **payload в ACK-пакете (0–32 Б)** — ответные данные
  летят в подтверждении без отдельного кадра (у нас — главный резерв: ACK +
  прогресс/статус одним кадром).
  <https://web.archive.org/web/2021id_/https://infocenter.nordicsemi.com/pdf/nRF24L01P_PS_v1.0.pdf>
  (оригинал: nRF24L01+ Product Specification v1.0, Nordic Semiconductor),
  <https://www.bitcraze.io/documentation/repository/crazyradio-firmware/master/functional-areas/usb_radio_protocol/>.
- **Приоритеты трафика**: в Wi-Fi это WMM (4 AC с разной приоритетностью
  доступа, маппинг IP Precedence → AC через `IP_TOS`; у AC_VO — без A-MPDU, у
  остальных — с Block Ack): 
  <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/wifi-mac-protocols.html>.
  Для ESP-NOW MAC-приоритетов нет — приоритеты «команды > ACK > телеметрия >
  OTA» придётся делать в нашей TX-очереди (это ровно v1-QoS из roadmap C5).
- **Zigbee/IEEE 802.15.4 specifics** (число повторов APS, backoff): в доступных
  первоисточниках не подтверждено (спеки CSA/IEEE платные) — не выдумываем.

#### 3.1.3 Эффективность байтов

- **Сжатие OTA-диффов — индустриальный стандарт**: Android OTA (A/B и
  Virtual A/B) применяет в `update_metadata.proto` операции **SOURCE_BSDIFF,
  BROTLI_BSDIFF, PUFFDIFF, REPLACE_XZ** (и др.) — т.е. диффы по старому образу
  + лёгкое сжатие:
  <https://android.googlesource.com/platform/system/update_engine/+/refs/heads/main/update_metadata.proto>.
- **heatshrink** (LZSS-подобный, для embedded/real-time): «as low as 50 bytes»
  RAM на декомпрессию, статическое выделение — идеален для приёмника на
  микроконтроллере: <https://github.com/atomicobject/heatshrink>.
- **LZ4**: сжатие >500 МБ/с/ядро, декомпрессия в ГБ/с (для RP5/PC-стороны и
  логов): <https://github.com/lz4/lz4>.
- **Header compression, идеи 6LoWPAN**: IPHC сжимает IPv6-заголовок за счёт
  общего контекста (stateless+stateless multicast, UDP-NHC):
  <https://www.rfc-editor.org/rfc/rfc6282>. **Идея для blimpnet**: типичный
  кадр-поток от одного src повторяет src/dst/type/ttl — можно сжимать
  заголовок до «изменений» (флаг + дельты seq/len) при передаче батчем.
- **MAVLink**: заголовок 12 Б, максимум кадра 280 Б; ATTITUDE (28 Б payload)
  → 40 Б кадра ≈ **70% полезности**:
  <https://mavlink.io/en/guide/serialization.html>. Поднять полезность:
  batching мелких сообщений в один blimpnet-кадр (у нас payload 240 Б против
  255 у MAVLink, заголовок 13 Б — при полном payload эффективность **~95%**;
  FILE_CHUNK добавляет 4 Б offset → 236/253 ≈ **93%**). Встроенного батчинга
  у MAVLink нет (**не подтверждено**), мультиплекс делается на транспорте.

#### 3.1.4 Фрагментация и размеры

- Базовый ориентир 802.15.4: PHY-пакет **127 Б**, полезных данных в MAC-кадре
  **102 Б**; из-за этого 6LoWPAN вводит FRAG1/FRAGN с заголовком датаграммы
  (datagram_size + datagram_tag, ~4 Б на фрагмент + потеря при повторе):
  <https://www.rfc-editor.org/rfc/rfc4944>. Наша схема (237 Б на не-последний
  фрагмент, свой seq/ACK на фрагмент) тяжелее по overhead, но каждый фрагмент
  надёжен независимо — для нашего размера сообщений (≤1024 Б) это приемлемо.
- **ESP-NOW v2 (1470 Б)** — главный рычаг: наш кадр 253 Б занимает ~17%
  доступного пакета. Увеличение FILE_CHUNK до ~1000–1200 Б данных (там же
  снимается generic-фрагментация RPC-ответов) снижает число кадров/ACK и
  нагрузку обратного пути. Спеку v0 придётся дополнить переговорами MTU
  (HELLO несёт max frame), с fallback на 250 Б для v1-совместимости.
  <https://github.com/espressif/esp-idf/blob/release/v5.5/components/esp_wifi/include/esp_now.h>
- Wi-Fi-транспорт: A-MPDU/A-MSDU агрегируются драйвером («AMPDU can greatly
  improve the Wi-Fi throughput»; A-MSDU TX — по флагу), Wi-Fi-фрагментация TX
  на ESP32 **не поддерживается** (только RX):
  <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/wifi-mac-protocols.html>.
  Вывод: для UDP-транспорта крупные датаграммы и батчи эффективнее мелких.
- Оптимальный размер чанка под UART: ограничение — только наш кадр (253 Б);
  под ESP-NOW v1 — 250 Б payload; замеров «оптимума» в первоисточниках нет
  (**не подтверждено**) — считаем по overhead: 236 Б данных на 253 Б кадра.

### 3.2 Расширение транспортов blimpnet

#### 3.2.1 Кандидаты в транспорты (зал: 2 FC + 3 ESP + RP5)

| Транспорт | Пропускная способность | Задержка | Дальность | Цена подключения | Применимость к нам |
|---|---|---|---|---|---|
| **Wi-Fi UDP/TCP (STA)** | UDP 30/30, TCP 20/20 Мбит/с (ESP32, лаб.) <sup>1</sup> | единицы–десятки мс при `WIFI_PS_NONE`; дефолтный power-save — до DTIM-цикла <sup>1</sup> | зал, 1 AP | уже есть в чипе; нужен AP; coex с ESP-NOW на одном канале <sup>2</sup> | **bulk-канал**: OTA, файлы, логи, видео; не для жёсткого RC |
| **ESP-NOW (v2, текущий)** | ~250 кбит/с ориентир DroneBridge; в поле — **не подтверждено** <sup>3</sup> | rtt 3–5 мс (наш замер) | зал | уже стоит | **основной критичный канал** |
| **ESP-NOW LR / Wi-Fi LR** | 250/500 кбит/с <sup>4</sup> | **не подтверждено** | заявлено до ~1 км (DroneBridge) <sup>3</sup> | флаг прошивки, обе стороны ESP | дальний/резервный профиль для большого зала |
| **BLE 5 (S3)** | PHY 125/500 кбит/с/1/2 Мбит/с <sup>5</sup>; реальный GATT-throughput — **не подтверждено** | **не подтверждено** | ~10–30 м (оценка, не подтверждено) | уже есть в чипе | только конфигурация/диагностика, не телеметрия |
| **nRF24L01+ / crazyradio (ESB)** | 250 кбит/с–2 Мбит/с, payload 1–32 Б <sup>6</sup> | аппаратный auto-ack + до 15 ретрансмитов <sup>6</sup> | ~100 м (crazyradio PA; **не подтверждено**) | SPI-модуль + драйвер | экспериментальный резерв; hw-ACK с payload — интересная модель |
| **LoRa (SX1276)** | FSK до 300 кбит/с; LoRa-модуляция — чувствительность −146.5 дБм, +20 дБм, link budget 168 дБ; конкретные LoRa kbps — **не подтверждено** <sup>7</sup> | высокая (оценка) | км (не наш масштаб) | модуль + драйвер | **не подходит**: слишком медленно для телеметрии/OTA |
| **OpenThread/Thread** | 6LoWPAN поверх 802.15.4 (~сотни кбит/с; **не подтверждено**) | **не подтверждено** | mesh | **НЕ на S3**: нужен чип с 15.4 (H2/C6/C5) или внешний RCP <sup>8</sup> | отложить; интересен как mesh-стек (IPv6/6LoWPAN/MLE/Mesh Routing <sup>9</sup>) |
| **CRSF/ELRS-passthrough** | downlink ~590–2375 Б/с (режимы 250Hz–F1000) <sup>10</sup> | низкая (RC-приоритет) | как у ELRS | уже есть (UART FC↔RX 460800) | **независимый канал** телеметрии/аварий, не bulk |
| **USB CDC (S3/FC)** | Full-speed USB 12 Мбит/с (S3: USB OTG FS) <sup>5</sup> | мс и ниже | кабель | уже есть | земля/стенд/флеш; «USB-база» вместо моста |
| **UART / RS-485** | 921600 бод ≈ 92 кБ/с (наш конфиг) | мкс–мс | кабель / шина | уже есть | FC↔ESP — основа; RS-485 (полудуплекс-шина мультидроп) — для проводной базы; цифры TI app note **не подтверждено** (сайт TI недоступен из среды) |

Источники: 1 — <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/wifi-driver/wifi-performance-and-power-save.html>;
2 — <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/coexist.html>;
3 — <https://ardupilot.org/copter/docs/common-esp32-telemetry.html>,
<https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/drone-swarm-control.md>;
4 — <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_wifi.html>;
5 — <https://www.espressif.com/sites/default/files/documentation/esp32-s3_datasheet_en.pdf>
(ESP32-S3 Series Datasheet v2.2: 2.4 GHz Wi-Fi b/g/n + Bluetooth 5 LE,
скорости BLE 125 Кбит/с–2 Мбит/с, Full-speed USB OTG; IEEE 802.15.4 — отсутствует);
6 — <https://web.archive.org/web/2021id_/https://infocenter.nordicsemi.com/pdf/nRF24L01P_PS_v1.0.pdf>
(nRF24L01+ Product Specification v1.0: 250 kbps/1/2 Mbps, Enhanced ShockBurst —
auto-ack с payload, auto-retransmit до 15, 6 pipe MultiCeiver «1:6 star»),
<https://www.bitcraze.io/documentation/repository/crazyradio-firmware/master/functional-areas/usb_radio_protocol/>
(Crazyradio: ESB PTX with acknowledge, payload 1–32 Б, ACK-payload 0–32 Б,
ARD/ARC, data rate 250Kbps/1Mbps/2Mbps);
7 — <https://web.archive.org/web/20130425110219id_/http://semtech.com/apps/filedown/down.php?file=sx1276.pdf>
(SX1276 Datasheet, Semtech);
8 — <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/openthread.html>
(OpenThread в ESP-IDF: standalone — чипы с 15.4 (ESP32-H2, ESP32-C6, ESP32-C5),
RCP-режим — 15.4-чип к хосту по SPI/UART);
9 — <https://github.com/openthread/openthread> (Thread 1.4.0: IPv6, 6LoWPAN,
IEEE 802.15.4, Mesh Link Establishment, Mesh Routing);
10 — <https://www.expresslrs.org/software/mavlink/> (таблица Throughput per RF Mode;
подробности — `research-elrs-mavlink-compat.md`).

#### 3.2.2 Транспортная абстракция: как делают другие

- **Zephyr**: единая буферная абстракция `net_buf` (пулы, цепочки фрагментов
  `net_buf_simple`/`net_buf`/`net_buf_pool`) — транспорт и стек обмениваются
  одним типом буфера, «нулевое копирование» между слоями:
  <https://docs.zephyrproject.org/latest/doxygen/html/group__net__buf.html>.
- **PX4 (MAVLink)**: несколько mavlink-инстансов (по числу линков) + опция
  `-f` — «Enable message forwarding to other Mavlink instances» — маршрутизация
  между линками на уровне инстансов, без отдельного роутера:
  <https://docs.px4.io/main/en/modules/modules_communication.html>.
- **micro-ROS (uxrce-dds)**: у клиента встроенные транспорты UDPv4/v6, TCPv4/v6,
  Serial и **Custom transport** (собственный транспорт через единый C-API —
  это ровно наш случай «ESP-NOW поверх своего API»):
  <https://github.com/eProsima/Micro-XRCE-DDS-Client>; агент — UDP/TCP и serial:
  <https://github.com/micro-ros/micro-ROS-Agent>.
- **MAVSDK**: мониторинг нескольких соединений (`add_any_connection()` с URL
  `udpin/udpout/tcpin/tcpout/serial`) — несколько транспортов одновременно,
  авто-обнаружение систем:
  <https://mavsdk.mavlink.io/main/en/cpp/guide/connections.html>.
- **WireGuard**: «cryptokey routing» — пир идентифицируется ключом, а не
  адресом/интерфейсом; пир может «кочевать» между путями. **Идея для нас**:
  идентичность узла = `src` в кадре, транспорт безликий; наш дедуп `(src,seq)`
  уже транспорт-независим — это позволяет принимать один поток по нескольким
  путям (failover/bonding) без изменений протокола:
  <https://www.wireguard.com/protocol/>.
- **Bonding/multipath**: MPTCP (RFC 8684) — агрегация путей на уровне TCP с
  связанным контролем перегрузки; тяжело для МК. **Оценка**: нам нужен проще —
  active/passive failover per traffic class (bulk по Wi-Fi, критичное по
  ESP-NOW), bonding — только когда будет второй широкополосный канал.
  <https://www.rfc-editor.org/rfc/rfc8684>.

**Где должна проходить граница «транспорт / протокол» — оценка по нашему коду:**
- Сегодня `net_transport.hpp` — это один метод `transmit(frame,len)->bool`
  (контракт «буфер живёт на время вызова»). Приём идёт **мимо** интерфейса:
  `Router::on_bytes()` (UART) / `Router::on_frame()` (ESP-NOW/UDP) — вызываются
  колбэками транспортов напрямую. У `EspNowTransport` есть `set_bridge(hook)`
  — мост UART↔ESP-NOW зацеплен за конкретный транспорт, а не за роутер.
  `transmit()` возвращает только bool; `Router::send()` результат **игнорирует**
  (кадр крутится в pending до ретрансмита 3×500 мс), счётчик `tx_fail` есть
  только в транспорте.
- **Что менять (минимум для второго транспорта и для скорости)**:
  1. `Transport`: +`mtu()`, +`tx_complete/tx_error` (или очередь с явным
     backpressure), +`link_up/link_down`; приём — единым `on_frame` через
     интерфейс (убрать `on_bytes` из роутера в адаптер транспорта).
  2. **TX-очередь с приоритетами в роутере** (COMMAND/ACK > TELEMETRY >
     FILE_*), откуда транспорт жуёт кадры; отправка ACK/статусов **из
     задачи**, не из WiFi-колбэка (снимает H2).
  3. Мост перенести из `EspNowTransport` в слой роутера/fanout (снять H3).
  4. HELLO несёт MTU/возможности (v2-пакеты, LR) — согласование размеров чанка.

#### 3.2.3 Mesh/многохоп: нужна ли маршрутизация вместо flood

- **На 5 узлах — нет.** Flood с TTL=8 и дедупом даёт максимум O(N²) копий при
  N=5 — это единицы кадров; наш замер rtt 3–5 мс/хоп подтверждает дешевизну.
  Маршрутизация окупится, когда (а) узлов станет больше ~10, (б) пойдут
  bulk-потоки (OTA на несколько бортов), (в) появятся хопы через медленные
  транспорты.
- Кандидаты «с полки» и их применимость:
  - **RPL** (RFC 6550) — маршрутизация для LLN (DAG, Trickle, lossy links) —
    используется в Thread; лёгкая, но требует IPv6-стека поверх нас:
    <https://www.rfc-editor.org/rfc/rfc6550>.
  - **OLSR** (RFC 3626) — проактивный link-state с MPR; контрольный трафик
    избыточен для 5 узлов: <https://www.rfc-editor.org/rfc/rfc3626>.
  - **batman-adv** — L2-mesh как kernel-модуль Linux (для RP5, не для ESP):
    <https://www.open-mesh.org/projects/batman-adv/wiki>.
  - **ESP-WIFI-MESH** — дерево, per-hop 10–30 мс, root-бутылочное горлышко, не
    совместим с «IP на всех» (см. `research-esp32-repeater.md`):
    <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/esp-wifi-mesh.html>.
- **Оценка**: для v1 достаточно «next-hop по таблице соседей из HELLO»
  (у каждого узла уже есть hops-таблица) для unicast-потоков (OTA), сохранив
  flood для broadcast/управления. Полный mesh-стек (BATMAN/RPL/Thread) —
  только при росте сети за 10 узлов и появлении репитеров.

---

## 4. Рекомендации (две приоритизированные очереди)

### Очередь «Скорость»

| # | Действие | Выгода | Цена | Что трогать |
|---|---|---|---|---|
| S1 | **Обход моста: UART1 шлюза (921600) как полноценный blimpnet-порт** (PC = узел 0x0000 через USB-UART). Это же — пункт плана handoff §4.2 | снимает потолок 115200 (~×8), убирает H3 (обратный путь через fwrite в консоль), разблокирует e2e OTA | мало: `UartTransport` уже есть; нужна обвязка в прошивке и клиенте | `firmware/esp/main` (app_main: второй UART-транспорт в fanout), `tools/fleet/ota.py` (serial-транспорт), спека: адресация 0x0000 |
| S2 | **Оконная передача + прикладной прогресс — оформить в спеку**: FILE_PROGRESS (0x33, cumulative `written`), ACK-piggyback (статус в ответ на чанк), повтор по «неизвестному» | OTA-надёжность при встречном трафике (подтверждено стендом), скорость ×окно (4+) против stop-and-wait | средняя: net_ota (C++), ota.py, golden-векторы, спека v0.1 | `src/core/net/net_ota.hpp`, `tools/blimpnet/`, `tests/test_net_ota.cpp`, `firmware/docs/p2p-network.md` |
| S3 | **Крупные чанки на ESP-NOW v2** (FILE_CHUNK ~1000–1200 Б данных; MTU-переговоры через HELLO, fallback 250 Б) | в 4–5 раз меньше кадров/ACK → меньше коллизий обратного пути, выше goodput; overhead падает до ~2% | средняя: MTU-awareness в net_ota/net_frag, миграция golden-векторов | `src/core/net/net_frag.hpp`, `net_ota.hpp`, `net_node.hpp` (HELLO-поле), зеркало Python |
| S4 | **TX-дисциплина в узле**: очередь TX с приоритетами (COMMAND/ACK > TELEMETRY > FILE_*), ACK/статусы — из задачи, не из WiFi-колбэка; результат `transmit()` не игнорировать (бэкпрешер) | закрывает гипотезы H1/H2 главного OTA-бага; стабильность обратного пути | средняя: task_queue уже есть, нужна очередь в роутере/транспорте | `src/core/net/net_router.hpp` (send/ACK paths), `firmware/esp/main/transport_espnow.cpp`, `task_queue.hpp` |
| S5 | **Сжатие OTA-диффов** (bsdiff/puffdiff по предыдущему образу — практика Android; heatshrink для МК, LZ4 для RP5/PC) | размер OTA ×2–10 (для повторных прошивок — наш основной сценарий) | выше: офлайн-тул (delta-генератор), память/время на приёмнике | новая утилита в `tools/`, опционально FILE_DELTA-тип в спеке v1 |
| S6 | **Header compression + batching мелких сообщений** (идеи 6LoWPAN IPHC; HELLO/PONG/статусы в одном кадре) | меньше служебных кадров в эфире | низкая, но маргинальная выгода при нашем размере кадра | `net_codec`/`net_node`, спека v1 |

### Очередь «Транспорты»

| # | Действие | Выгода | Цена | Что трогать |
|---|---|---|---|---|
| T1 | **Транспортная абстракция v1** (список правок §3.2.2: mtu, tx-complete/бэкпрешер, link-события, единый on_frame, мост из транспорта в роутер) | все дальнейшие транспорты — «подключил и забыл»; это же закрывает S4 | средняя, разовая; требует аккуратной миграции тестов | `src/core/net/net_transport.hpp`, `net_fanout.hpp`, `net_router.hpp`, `firmware/esp/main/*`, `tools/blimpnet/transports.py` |
| T2 | **Wi-Fi UDP-транспорт (STA → AP на RP5)** для bulk (OTA, файлы, логи, будущее видео) | до 30/20 Мбит/с (лабораторный потолок) — запас на годы | AP + power-save (`WIFI_PS_NONE`) + соседство с ESP-NOW на одном канале; маршрутизация по типам трафика | новый `UdpTransport` в esp/main, спека (транспортные метки), `tools/blimpnet` (udp-адаптер уже заявлен в спеке) |
| T3 | **USB CDC/UART как «базовый» транспорт** (S1 + USB-база без моста) | надёжность стенда/базы, снятие моста | низкая | esp/main, fleet |
| T4 | **ESP-NOW LR профиль** (250/500 кбит/с, обе стороны ESP) — включаемый режим для большого зала | дальность до ~1 км (DroneBridge), стабильность за стенами | throughput ↓; нужен канал-менеджмент (CHANNEL_SWITCH уже есть) | `transport_espnow.cpp` (WIFI_PROTOCOL_LR), channel_mgr |
| T5 | **nRF24/crazyradio как экспериментальный канал** (2 Мбит/с, hw auto-ack с payload) | аппаратный ACK схлопывает нашу проблему обратного пути на радиоуровне | железо + SPI-драйвер + ещё один транспорт (сначала нужен T1) | прототип поверх net_transport |
| T6 | **ELRS-passthrough (MAVLink) как независимый канал телеметрии/аварий** (см. `research-elrs-mavlink-compat.md`) | независимость от нашей сети; RC+телеметрия уже проверены | низкая (уже исследовано и частично есть в FC) | FC: mavlink/link (уже), спека: прокси-узлы 0x0021/0x0022 |
| T7 | **BLE — только конфигурация/диагностика; LoRa — исключить; OpenThread — отложить** (не на S3: нужен 15.4-чип/RCP) | не тратим время на неподходящее | — | — |

---

## 5. Чек-лист замеров и экспериментов

**Методика замера throughput (применить к S2/S3/T2):**
1. Goodput = полезные байты приложению / время: гонять `fleet ota` на
   заведомо большой файл (512 КБ+), фиксировать `confirmed`/сек; сравнить
   режимы: stop-and-wait, окно 4/8/16, чанк 235 Б vs ~1000 Б (после S3).
2. Лосс-профиль: burst 16 кадров × N итераций, считать потери в каждую
   сторону отдельно (прямой/обратный) — уже есть заготовка в `tools/esp_node.py`.
3. Bidirectional stress: одновременно OTA + PING + RPC-статусы — замерить
   RTT-распределение и потери обратного пути (главный сценарий бага).
4. Wi-Fi-coex (для T2): тот же прогон при активном UDP-потоке через AP —
   деградация ESP-NOW (**количественно не подтверждено** в доках — наши цифры
   будут первыми для проекта).
5. Инструменты: esp-now `cmd_iperf` (<https://github.com/espressif/esp-now/blob/master/src/debug/src/commands/cmd_iperf.c>),
   iperf3 RP5↔ESP для Wi-Fi, наши golden/симы для регрессии.

**Эксперименты по OTA-багу (по порядку практичности — из handoff §4 + гипотезы §2.3):**
1. Счётчики `stats` шлюза до/после замирания: rx растёт, а stdout молчит →
   мост (H3); rx не растёт — радио (H1/H2).
2. Логировать на шлюзе: возвраты `esp_now_send` (особенно `NO_MEM`),
   `tx_fail`, `free_pending()/send_failed` роутера — проверить корреляцию
   замирания с исчерпанием `kMaxPending=8` (H4).
3. Отправлять ACK/статусы из задачи (task_queue), не из recv_cb (H2) —
   сравнить порог «~9 обменов».
4. UART1 шлюза как blimpnet-порт (S1) — исключает мост из цепи целиком.
5. Минимальная репродукция без OTA: ping-pong «252 Б вперёд / 15 Б назад» с
   нарастающей частотой до замирания — снимает зависимость от OTA-логики.
6. Окно 4/8/16 и «повтор тем же кадром» vs «новый seq» — подтвердить, что
   дедуп-пере-ACK снимает проблему потери ACK (уже зафиксировано в ota.py).

**Что проверить на железе:**
1. Сквозной прогон FC↔ESP↔ESP (C2) с живой FC (не трогать порт FC параллельного
   агента!); пины UART TX=17/RX=18 ↔ Mamba PB6/PB7.
2. Потеря соседа 0.41 с / возврат 0.2 с — воспроизводимость при 2 и 3 узлах и
   при батч-трафике.
3. Конфиг флеша образа 2 МБ → 8 МБ (предупреждение при старте).
4. Интерференция ELRS 2.4 ГГц ↔ ESP-NOW при активном OTA (LQ пульта + потери
   blimpnet одновременно).
5. После S3: проверить поведение v1-совместимости (кадры >250 Б на v1-устройство
   — усечение/отбрасывание по доке esp_now) — HELLO-переговоры MTU.

---

Исследование выполнено AI-агентом; перед использованием проверить пункты раздела 5.
