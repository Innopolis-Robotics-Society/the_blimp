# Handoff: UART FC ↔ esp1 — blimpnet-мост по проводу — 2026-12-12

Ветка `task/uart-fc-esp-bridge`, рабочее дерево агент-исполнителя. Задача:
«Оставил FC и esp1, нужно настроить uart между ними» (issue нет). Провод уже
подключён: **FC uart2 (PA2/PA3) ↔ esp1 GPIO4(TX)/GPIO5(RX)**. Результат: линк
поднят и подтверждён на живом железе в обе стороны; проведена fix-итерация по
строгому ревью (REQUEST_CHANGES → все находки исправлены, см. раздел ниже).
Изменения **НЕ закоммичены** (git-операции — координатор).

## Fix-итерация по ревью (REQUEST_CHANGES: 2 MAJOR + 5 NIT)

Все находки исправлены; после правок — полный прогон (ctest 36/36, pytest 517),
кросс-сборка FC, сборка esp и **повторная аппаратная проверка** (см. «Что
подтверждено на железе», числа после fix-итерации).

| Находка | Что изменено |
|---|---|
| **MAJOR-1** дефолты бода разошлись (FC 115200 vs ESP 921600) | `esp/main/Kconfig.projbuild`: `BLIMP_UART_BAUD` → `default 115200` (+ help: синхрон с `BLIMP_ESP_UART_BAUD` в `src/blimp_config.h`); **`esp/sdkconfig`**: `CONFIG_BLIMP_UART_BAUD=115200` — sdkconfig липкий и переопределяет Kconfig, поэтому для фактической синхронизации нужны оба файла. **Дефолт бода теперь 115200 на обеих сторонах**; свежий узел без NVS говорит 115200, как и FC |
| **MAJOR-2** net-поток делил автомат разбора MAVLink с USB (`Source::Usb`) | `src/core/mavlink/link.hpp`: `Source::Net = 2` + `rx_[3]` (мелкая правка перечисления/массива — по формулировке ревью); `src/main.cpp`: `on_net_mavlink` → `Source::Net`. У каждого из трёх потоков (radio/usb/net) — свой автомат (контракт link.hpp:184). **Проверено на стенде при одновременном USB+net трафике**: RC_CHANNELS_OVERRIDE @10 Гц по USB разобран и применён (stick-эхо RC_CHANNELS показывает точные значения), и одновременно все ping по blimpnet отвечены (9/9 notice + 9/9 PONG, счётчики без пропусков) |
| **NIT-1** `send_mavlink` обещал 1023 Б при пределе доставки 948 Б | `net_mavlink_bridge.hpp`: `kMaxMavlinkChunkLen = 4*kFragChunkSize-1 = 947` (байт подтипа), `make_mavlink_payload`/`send_mavlink` отвергают больше — молчаливый путь «отправлено → не доставлено» закрыт, граница привязана к задаче на фикс `net_frag` («Ловушки» №5) |
| **NIT-2** в handoff нет раздела «Допущения» | добавлен раздел «Допущения» (ниже) |
| **NIT-3** тест PONG не сверял эхо payload | `test_net_mavlink_bridge.cpp`: `bridge_service_ping_consumed` сверяет payload PONG с таймстампом PING байт в байт |
| **NIT-4** `uart` принимал `tx==rx` и flash-пины | `esp/main/console.cpp`: валидация `tx != rx`, GPIO 0..48 без 26..32 (flash ESP32-S3); usage обновлён; проверено на железе: `uart 115200 4 4` и `uart 115200 4 30` → `usage: ... tx != rx`, валидные принимаются |
| **NIT-5** `net_seq_seed` — регистры RNG в суперцикле | вынесено в драйвер `src/drivers/rng_stm32.hpp/.cpp` (`blimp::drivers::random_u32()`, RNG + ограниченное ожидание + фоллбэк на тики/циклы), зарегистрирован в `cmake/firmware.cmake`; `main.cpp` только вызывает драйвер (суперцикл — клей) |

## Что сделано

### FC (прошивка)

- **`src/core/net/net_mavlink_bridge.hpp` (новый)** — адаптер «MAVLink внутри»
  (docs/p2p-network.md: payload TELEMETRY 0x10 с префиксом-подтипом
  `kTelemetryMavlink=0x01`): `make_mavlink_payload`/`parse_mavlink_payload`
  (wrap/unwrap, предел `kMaxMavlinkChunkLen`), класс `MavlinkBridge` (обвязка
  Router + NodeApp): наружу кусок MAVLink-потока → TELEMETRY-сообщение
  (длиннее 240 Б — фрагментацией), внутрь — TELEMETRY с MAVLink-подтипом →
  колбэку; service (PING→PONG и т.п.) потребляет NodeApp; всё доставленное
  считается в `Stats` и уведомлении `RxNotice` (наблюдаемость). Чистое ядро,
  без HAL/POSIX/stdio/динамики.
- **`src/core/net/net.hpp`** — зонтик: добавлен include нового модуля.
- **`src/core/mavlink/link.hpp`** — `Source::Net` + `rx_[3]`: отдельный
  автомат разбора MAVLink для net-потока (fix MAJOR-2).
- **`src/drivers/rng_stm32.hpp/.cpp` (новый)** — аппаратный RNG (seq_start
  blimpnet; fix NIT-5).
- **`src/main.cpp`** — только клей: `EspNetTransport` (net::Transport поверх
  `Stm32Uart`), функциональные static-объекты net-стека (NetConfig → Router →
  NodeApp → MavlinkBridge; `seq_start` — `random_u32()`), чтение `esp_uart` →
  `router.on_bytes`, `router.tick`/`node_app.tick` (HELLO 200 мс) в суперцикле,
  телеметрия `link.encode_due` → `net_bridge.send_mavlink` (best-effort),
  входящие MAVLink-куски → `link.parse(Source::Net)` (события RC/reboot
  применяются как radio/usb), наблюдаемость: STATUSTEXT «net: rx N type=0xTT
  src=0xSSSS» и «net: svc N short M» раз в секунду.
- **`src/blimp_config.h`** — новые ручки: `BLIMP_NODE_ID` (0x0001, таблица
  адресации), `BLIMP_NET_HELLO_PERIOD_MS` (200 — меньше таймаута соседа 400 мс),
  `BLIMP_NET_RXLOG_PERIOD_MS` (1000); **`BLIMP_ESP_UART_BAUD`: дефолт
  115200** (обоснование — «Ловушки» №2; ручка синхронизирует обе стороны,
  вернуть 921600 одной строкой после DMA-фикса DShot/UART).

### ESP-узел (прошивка)

- **`esp/main/console.cpp`** — команда `uart [<baud> [tx rx]]`: без аргументов
  показывает конфиг (tx/rx/baud), пины GPIO меняются парой (валидация:
  0..48, без flash 26..32, `tx != rx`), всё в RAM (`save` → NVS, `reboot`);
  `info` показывает пины: `uart=on (baud 115200, tx 4, rx 5)`.
- **`esp/main/app_main.cpp`** — фикс наблюдаемости моста: PONG печатается **ДО**
  анти-флуда (в потоке телеметрии FC бюджет 20 строк/с съедался — pong не был
  виден) + счётчик принятых PONG `( #N )`.
- **`esp/main/Kconfig.projbuild` + `esp/sdkconfig`** — дефолт
  `BLIMP_UART_BAUD` = 115200, синхронизирован с FC (fix MAJOR-1).

### Тесты

- **`tests/test_net_mavlink_bridge.cpp` (новый, 8 кейсов)**: wrap/unwrap
  round-trip и отказы (cap/пусто/чужой подтип/короткий payload); мост на
  MemMedium: телеметрия наружу (payload [0x01][MAVLink]), фрагментация куска
  900 Б (4 фрагмента) с обратной сборкой, граница доставки `kMaxMavlinkChunkLen`
  (947 — собирается, 948+ — отвергается с `tx_failed`), входящие TELEMETRY →
  колбэк с точным совпадением байтов, service PING→PONG (потребляется NodeApp,
  до колбэка не доходит; payload PONG — эхо таймстампа PING байт в байт), учёт
  «прочих» (ECHO, чужие подтипы) + `RxNotice` (count/src/type, сброс).
- `tests/CMakeLists.txt` — одна строка: `add_blimp_test(test_net_mavlink_bridge)`.

### Сборки (все чистые)

- хост: `cmake -S . -B build && cmake --build build` — 0 warnings;
  `ctest --test-dir build` — **36/36 Passed** (включая все существующие).
- pytest: `tools/blimpnet/tests + tools/fleet/tests` — **517 passed**.
- кросс FC: `cmake -B build-fw -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-arm-none-eabi.cmake && cmake --build build-fw`
  → `build-fw/blimp_fc.bin` (89796 Б); warnings — только 8 известных
  newlib-заглушек (baseline).
- esp: `idf.py build` (ESP-IDF 5.5) → `esp/build/blimp_node.bin`, 0 warnings.

## Что подтверждено на железе

Стенд: FC Mamba F722 (`/dev/ttyACM1`, USB-телеметрия MAVLink) + esp1
(`/dev/ttyACM0`, консоль UART0 @115200). Оба прошиты сборками из этого дерева
(после fix-итерации — повторно).

1. **esp1 — конфиг UART (критерий 1)**: NVS `uart_tx=4, uart_rx=5,
   uart_baud=115200`; **пережил несколько ребутов** (проверено `info` после
   `reboot`), виден в консоли: `node 0x0012 ... uart=on (baud 115200, tx 4,
   rx 5) ...`. Дефолт бода без NVS — 115200 на обеих сторонах (fix MAJOR-1).
2. **FC→esp1 (критерий 3а)**: у esp1 `stats`: `uart: rx_bytes` растут
   (~2 КБ/с), net-счётчики растут (`rx=4493 delivered=3704 fwd=4098` на
   2.5 мин после старта, ≈57 кадров/с); `neighbors`:
   `0x0001 role=1 app_ver=1 hops=0 seen 78 мс назад (372 HELLO)`;
   `led=linked`.
3. **esp1→FC (критерий 3б)**: `ping 0x0001` из консоли esp1 → FC принимает
   кадр и **авто-отвечает PONG**: round-trip виден на esp1
   (`pong ← 0x0001, rtt 21..185 мс (#N)`); наблюдаемость на FC через
   USB-телеметрию: `STATUSTEXT «net: rx 1 type=0x02 src=0x0012»` по кадру,
   `«net: svc N short M»`; `echo 0x0001 hello-fc` → `«net: rx 1 type=0x7E
   src=0x0012»`.
4. **Замеры ping/pong после fix-итерации (20 × 1.2 с)**: FC принял 18 из 19
   отправленных консолью (~95%); **PONG увидено 18/18** — счётчики `#1..#18`
   **без пропусков** (обратный путь FC→esp1 без потерь); RTT 30–185 мс
   («Ловушки» №4 — батчинг чтения UART на esp).
5. **Одновременный USB+net трафик (fix MAJOR-2, перепроверка на стенде)**:
   RC_CHANNELS_OVERRIDE (ch1..4 = 1234/1456/1678/1890, ch5 = 1000) @10 Гц по
   USB В ТЕ ЖЕ окно с ping по blimpnet: stick-эхо `RC_CHANNELS` показывает
   точные значения (55/84 кадров — остальные до/после окна подмены; в активном
   окне — 100%), и **все 9 ping приняты и отвечены** (9/9 notice + 9/9 PONG,
   счётчики непрерывные). До фикса два потока делили автомат разбора и
   теряли кадры друг друга.
6. **Стабильность (критерий 3в)**: esp1 `uptime 07:49→08:59` за минуту наблюдения
   (и 03:46→06:50 в 3-минутном прогоне до fix-итерации) без сбросов; FC
   `time_boot_ms` монотонно (323→430 с, 722 сэмпла, 0 ресетов; в длинном
   прогоне — 2012 сэмплов, 0 ресетов); потери: `crc_err +2` на ~10 500 кадров
   (≈0.02%), `dup=0`, `tx_fail=0`.
7. **Перепрошитый FC работает** (критерий 4): телеметрия/STATUSTEXT идут по USB,
   суперцикл стабилен.

**Замер при 921600 (первоначальный дефолт)**: esp1→FC терялось 25–70% кадров
(принималось 3/10 … 16/20 ping), FC→esp1 — без потерь. Смена бода на 115200
(обе стороны) дала ~5% потерь входа и 0% выхода. Обоснование — «Ловушки» №2.

## Допущения

1. **Бод 115200 вместо «по умолчанию 921600»** (CONTEXT §2.1) — вынужденное
   отступление по замерам («Ловушки» №2): при 921600 вход FC теряет 25–70%
   кадров из-за бит-банга DShot. Отступление зафиксировано, дефолты обеих
   сторон синхронизированы (fix MAJOR-1); возврат к 921600 — после DShot
   TIM+DMA или DMA-RX UART (одна строка в `blimp_config.h` + NVS/Kconfig).
2. **Пины 4/5 — через NVS, не дефолт Kconfig**: дефолты `BLIMP_UART_TX/RX_PIN`
   (17/18) не трогались — раскладка пинов может различаться по узлам
   (база/борт); для стенда пины прописаны provision'ом (консоль `uart ... 4 5`
   + `save`). Свежий узел без NVS требует provision пинов (бод — уже согласован).
3. **~5% остаточных потерь esp1→FC при 115200** (18–19 из 20 ping) — точная
   причина не выяснена (гипотезы: редкие коллизии с масками прерываний на
   длинных пачках байтов / флаки usbipd). Для надёжных типов это закрывается
   `need_ack` (ретрансмиссии blimpnet); для телеметрии (best-effort) приемлемо.
4. **unwrap «MAVLink внутри» на железе не проверен** (покрыт юнит-тестом
   `bridge_rx_to_sink`): нет инструмента, шлюзующего blimpnet-TELEMETRY в esp1.
   Критерий 3б в буквальной формулировке (ping/эхо/RPC из консоли) выполнен.
5. **Прежний образ esp1** (не из репо) — механизм его возврата не выяснен
   («Ловушки» №1); сейчас на обоих слотах — образ из этого дерева. Допущение:
   прежние фичи (`reset=/bridge=`-строки) не воспроизводились и не переносились
   (их источник не найден ни в репо, ни в git-истории).
6. **Узлы 0x0001 (FC) и 0x0012 (esp1)** — не «пара борта №1» по таблице
   адресации (конфиг стенда существовал до задачи, не менялся).

## Точка остановки

- Код готов и проверен; изменения в рабочем дереве, ждут коммита координатором
  (список файлов — «Что сделано»; `firmware/third_party` — симлинк для
  кросс-сборки, **не коммитить**; каталоги `build*/` — артефакты).
- Железо оставлено в рабочем состоянии: FC и esp1 прошиты сборками этого
  дерева, линк поднят (телеметрия течёт, ping/pong работает), NVS esp1:
  `node_id=0x0012 role=air channel=1 uart=115200/tx4/rx5`.
- esp1 прошит в **оба OTA-слота** (0x20000 и 0x1E0000) + otadata — см. «Ловушки»
  №1. Бэкап прежнего образа esp1: `/tmp/esp1_app_backup.bin` (1 МБ, чтение
  0x20000 до первых изменений).

## Ловушки

1. **Подмена OTA-образа на esp1 (не выяснено!)**: после прошивки app-слота
   (0x20000) с успешным verify мой образ работал (моя консоль отвечала), но
   позже esp1 «возвращался» на ПРЕЖНИЙ образ, которого НЕТ в репозитории
   (info с третьей строкой `reset=... bridge=...`, stats со строкой
   `bridge: ...`, мост с exit-маркером — ничего этого нет ни в одном коммите).
   Read-back показал: `ota_0` = прежний образ, `ota_1` = одна из моих сборок,
   otadata не менялся (seq=1). Механизм неизвестен (гипотезы: следы OTA-сессий
   прошлых стендовых работ / self-recovery). **Лечение, которое сработало**:
   одной командой esptool прошить сборку в ОБА слота + `ota_data_initial`.
   Координатору: выяснить происхождение прежнего образа («bridge=exit-marker»)
   и синхронизировать его источник с репо — на стенде работает образ из
   репозитория.
2. **921600 + бит-банг DShot = потери esp1→FC**: `Stm32Dshot::send_frame`
   гасит прерывания `__disable_irq()` на ~53 мкс на мотор-кадр (DShot300 × 4 +
   паузы ≈ 300 мкс каждого мс), а USART на F722 **без RX FIFO** (запас 2 байта
   = 22 мкс при 921600) — входящие байты/кадры молча гибнут (UART ORE):
   замерено 25–70% потерь входящих кадров при 921600. При 115200 байт (87 мкс)
   переживает маску — потери ~5% (остаток — см. «Допущения» №3).
   **Решение задачи**: дефолт бода 115200 на ОБЕИХ сторонах (FC
   `BLIMP_ESP_UART_BAUD` + ESP `CONFIG_BLIMP_UART_BAUD`, fix MAJOR-1).
   **Вернуть 921600** — после DShot через TIM+DMA (TODO в
   `cmake/firmware.cmake`) либо DMA-RX в `uart_stm32` (оба — отдельные задачи).
   DShot600 (маски короче) НЕЛЬЗЯ — на стенде давал скачки ESC
   (flashing.md, «DShot600 лечится DShot300»).
3. **Зомби-/dev/ttyACM\* (usbipd/WSL2)**: `read()` может падать «device reports
   readiness to read but returned no data» — лечится `usbipd.exe detach/attach
   --busid 1-2|1-9` и взятием самого свежего узла (`ls -l`). После каждого
   ребута FC (DFU-цикл) usbipd-сессия отваливается — attach нужен заново
   (FC = busid **1-9**, esp1 CH343 = busid **1-2**; в `tools/attach_usb.sh`
   дефолтные busid'ы устарели). Цикл прошивки FC: COMMAND_LONG (246, param1=3)
   по `/dev/ttyACM1` (`mavframes.build_frame_v2(76, struct.pack('<7fHBBB', 3.0,
   0,0,0,0,0,0, 246, 1,1,0), seq=11, sysid=255, compid=1)`) → attach 1-9
   (DFU перечисляется ~8–10 с — НЕ спешить с attach) → `tools/flash.sh
   build-fw/blimp_fc.bin` (verify чтением) → attach 1-9 после старта
   приложения. esptool на CH343 флаки («No more data to read») — повторить
   после detach/attach.
4. **Консоль esp1 тонет в потоке телеметрии FC** (десятки `rx: type=0x10` в
   секунду, анти-флуд 20 строк/с): в ПРЕЖНЕМ порядке on_deliver бюджет строк
   съедался телеметрией — PONG не печатался (выглядело как потеря пакетов, хотя
   кадры приходили). Исправлено (PONG до анти-флуда + счётчик). Остаточное:
   ответы команд консоли мешаются со стримом (фильтровать по префиксу), а RTT
   ping «плавает» 21–185 мс — это батчинг `uart_read_bytes(256, 100 мс)` в
   `transport_uart.cpp` (задержка доставки, не потеря; на телеметрию не влияет).
   **Приложение pymavlink на стенде легко «отставать» от потока** (50+ msg/s):
   recv-цикл с отправкой в том же потоке теряет до 75% RX (не баг прошивки) —
   для замеров держать отдельный reader-поток.
5. **Латентный баг `net_frag` (чужой код, НЕ правил — по правилам исполнителя)**:
   `Reassembler::push` считает `msg_len = (total-1)*237 + chunk_len` по
   ТЕКУЩЕМУ фрагменту: для не-последних фрагментов 5-фрагментного сообщения
   это 1185 > `kMaxMessageLen` (1024) → фрагменты дропаются, сообщения
   **949..1024 Б не собираются никогда** (фактический предел — 948 Б).
   Влияет на длинные RPC-ответы/OTA. Фикс — считать длину только по последнему
   фрагменту; завести отдельную задачу. Мой адаптер закрыл молчаливый путь:
   `kMaxMavlinkChunkLen=947` (fix NIT-1); тест на границе доставки есть.
6. **TX-кольцо FC усекает кадры при всплесках** (`Stm32Uart::write` пишет
   сколько влезло; `EspNetTransport` считает это в `tx_short`, видно в
   STATUSTEXT «short M»): за сессию — 2 обрыва. Кадр теряется; для надёжных
   типов используйте `need_ack` (ретрансмиссии blimpnet).
7. **Порядок полей COMMAND_LONG на проводе** — param1..7, потом
   command/target/confirmation (см. handoff-blimp-usb-2026-12-04); пример выше.
   **Ловушка инструментов**: `tools/fleet/mavframes.py::build_frame_v2` знает
   CRC_EXTRA не для всех сообщений (таблица покрывает 0/30/74/76/77/253) —
   кадр с «чужим» msgid (например RC_CHANNELS_OVERRIDE=70) уходит с неверной
   контрольной суммой и ПРОХОДИТ только мимо проверки CRC (FC его молча
   отбрасывает). Для таких сообщений собирать кадры pymavlink'ом
   (`mav.rc_channels_override_send(...)` или `MAVLink_*_message(...).pack()`).
8. **Kconfig vs sdkconfig на ESP**: `esp/sdkconfig` липкий и переопределяет
   дефолты Kconfig — правка только `Kconfig.projbuild` НЕ меняет поведение
   сборки (нужна синхронная правка `sdkconfig`, см. fix MAJOR-1).

## Следующие шаги

1. Координатор: ревью fix-итерации и коммит (Conventional Commits, англ.),
   напр. `feat: FC<->ESP blimpnet UART bridge ("MAVLink inside") + esp uart pin config`.
2. Задача: баг `net_frag` (5-фрагментные сообщения, «Ловушки» №5).
3. Задача: DShot через TIM+DMA (или DMA-RX в uart_stm32) → вернуть
   `BLIMP_ESP_UART_BAUD=921600` (FC) и NVS/Kconfig esp1 синхронно («Ловушки» №2).
4. Координатор: выяснить происхождение прежнего образа esp1 («Ловушки» №1) —
   фичи `reset=/bridge=`-строк не существуют в репо; бэкап:
   `/tmp/esp1_app_backup.bin` (и `the_blimp/firmware/esp/build/blimp_node.bin`).
5. Тюнинг (не критично): батчинг чтения UART на esp (RTT ping), счётчик
   TELEMETRY вместо `rx:`-строк на консоль.
6. Полноценный обмен «MAVLink внутри» в обе стороны: wrap (FC→сеть) подтверждён
   на железе потоком телеметрии; unwrap (сеть→`link.parse(Source::Net)`) покрыт
   юнит-тестом (`bridge_rx_to_sink`), но на железе не проверен — нет
   инструмента, шлюзующего blimpnet-TELEMETRY в esp1 (варианты: консольная
   команда esp «tx» / Python-зеркало `tools/blimpnet` поверх UART1).
