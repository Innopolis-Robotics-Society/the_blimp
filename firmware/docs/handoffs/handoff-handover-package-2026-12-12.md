# Handoff: хендовер-пакет документации (issue #38) — 2026-12-12

Ветка `task/38-handoff-docs`. Пакет создан в рабочем дереве, **НЕ закоммичен**
(git-операции — координатор). Внесена fix-итерация по итогам строгого ревью
(`REVIEW.md`, вердикт REQUEST_CHANGES) — все находки исправлены, см. раздел
«Fix-итерация» ниже.

## Что сделано

Собран передаваемый пакет документации (для нового человека/команды — чтобы
взять проект без устной истории). **Место пакета выбрано: `firmware/docs/handbook/`**
(не `backlog/handover/`): пакет — эксплуатационная документация firmware-части
(сборка, прошивка, сеть, полёты), он стоит рядом с первоисточниками
`firmware/docs/` (architecture/hardware/protocol/p2p-network/adr/handoffs) и
инструментами `firmware/tools/`; `backlog/` — планы/исследования/отчёты.
Заодно пакет оказался в том же каталоге, что и `docs/handoffs/` — точка входа
видна из указателей.

### Файлы (все новые)

| Файл | Раздел (критерий 1) |
|---|---|
| `firmware/docs/handbook/README.md` | точка входа/индекс: состав пакета, «первые 30 минут», карта первоисточников, конвенции |
| `firmware/docs/handbook/build.md` | **сборка**: окружение (WSL2, тулчейн 13.2.1, HAL v1.18.0, Python deps), хост-тесты (25 сьютов), smoke SITL, pytest (319), кросс-сборка F722, CI (3 job'а) |
| `firmware/docs/handbook/flashing.md` | **прошивка**: attach_usb/usbipd, `tools/flash.sh`, remote DFU (COMMAND_LONG 246/param1=3), `boot_test.sh --fault`, карман диагностики, ловушки старта (Go-старт, HAL-flash, IWDG, EP0/DFU-jump, зомби-порты, DTR/RTS) |
| `firmware/docs/handbook/network.md` | **сеть**: топология (звезда), blimpnet v0 (кадр/flood/ACK/фрагментация/ограничения), ESP-узлы (ESP-IDF, esp_node.py, NVS), fleet (doctor/discover/flash/provision/monitor/link-test/ota/reboot/cmd), дашборд `fleet web`, известный баг OTA |
| `firmware/docs/handbook/flight-procedures.md` | **полётные процедуры**: стенд с моторами (без пропеллеров), арминг ch5, приёмка безопасности, модель failsafe «потеря RC = Kill» (таблица политики + pan-pan уточнение), чек-лист привязного полёта, таблица «отказы → действия» |

Критерий 2 выполнен: пакет навигируемый (index → разделы → первоисточники),
каждый раздел ссылается на первоисточники (дублирование — только рабочие
команды/чек-листы), учтены свежие изменения (board-модули/карман диагностики,
sim-сенсоры/6-DOF-план/SITL-ручной контур, CI-пин тулчейна, модель failsafe
ACTIVE/STANDBY, MVP MicoAir H743). Статусы задач НЕ копируются — только ссылка
на `backlog/roadmap.md` (термины — по `GLOSSARY.md`).

### Фактическая сверка (критерий 3): команды прогнаны на этом дереве

- `cmake -S firmware -B build && cmake --build build` — 0 warnings;
  `ctest --test-dir build` — **25/25 Passed**;
- `./build/sim/blimp_sim --seconds 1` и `--arm --forward 1 --yaw 0.3` — работают
  (CLI-опции сверены с `sim/sitl/main.cpp`);
- `python3 -m pytest firmware/tools/blimpnet/tests firmware/tools/fleet/tests`
  — **319 passed** (blimpnet 57 + fleet 262);
- кросс-сборка: `./firmware/scripts/fetch_hal.sh`-процедура +
  `cmake -S firmware -B … -DCMAKE_TOOLCHAIN_FILE=…/toolchain-arm-none-eabi.cmake`
  — `blimp_fc/.bin/.hex`, `blimp_blinky.bin` собраны (warnings — только 8
  известных newlib-заглушек, baseline);
- CLI проверены `--help`: `python3 -m tools.fleet` (подкоманды включая
  `ota --via blimpnet --gateway` и `web`), `python3 tools/fleet`,
  `python3 -m tools.blimpnet`, `tools/bench.py`; существование путей из пакета
  проверено скриптом (0 битых относительных ссылок в markdown-линках).

### Fix-итерация по итогам строгого ревью (REVIEW.md, вердикт REQUEST_CHANGES)

Все находки ревью исправлены (область — только handbook/ и этот handoff):

1. **MAJOR-1** (`flight-procedures.md` §2, §5): убрано некорректное «Kill < 1 с»
   для текущей прошивки. Теперь указано: фактический таймаут T =
   `BLIMP_RC_TIMEOUT_MS` = **15 с** на Mamba F722 (временная мера до A7,
   `src/blimp_config.h`; быстрый аварийный стоп — **ch5 вниз**, мгновенно);
   «Kill < 1 с» помечен как **цель приёмки MVP MicoAir H743 V2** (таймаут
   ~500 мс на CRSF) с явной оговоркой платформенного различия. Также в §3
   определено T, в §1/§4 формулировки RC-loss приведены к факту. Найденное
   противоречие вынесено в список ниже (п. 9).
2. **MINOR-2** (`network.md`): в bash-блоке после `cd firmware/esp` путь к
   `esp_node.py` исправлен на рабочий (`../tools/esp_node.py`) + альтернатива
   из корня.
3. **MINOR-3** (`flight-procedures.md` §2): ссылка «чек-лист аварийных
   сценариев» поправлена с §5 (Риски) на §4 (этап V2) плана MVP; добавлена
   ссылка на §6 (чек-лист полёта).
4. **MINOR-4** (`network.md`): синтаксис `fleet cmd raw` приведён к реальному
   CLI (`cmd [--hex] node action data`): hex — только с `--hex`, иначе текст.
5. **NIT-5** (`flashing.md`): вердикт `SILENT` дополнен второй причиной
   (BOOT_ADD0 в «пустоту» / option bytes — или падение на старте).
6. **NIT-6** (`network.md`): в список fleet-команд добавлена `reboot` —
   описание handoff и файл теперь согласованы.

Повторная проверка после правок: ссылки пакета — 0 битых; факты значений
(`BLIMP_RC_TIMEOUT_MS = 15000U` и комментарий «временная мера до A7»,
синтаксис `fleet cmd`, вердикты `boot_test.sh`, §4/§6 плана MVP) сверены с
первоисточниками; прогоны (ctest/pytest/smoke/кросс) не затронуты правками
документации и подтверждены повторно (см. финальный отчёт).

## Точка остановки

Пакет готов (включая fix-итерацию по ревью — все находки MAJOR/MINOR/NIT
устранены, см. выше); прогоны зелёные (см. финальный отчёт). Ждёт:
(1) повторное ревью/коммит координатором, (2) проверка человеком — явно
**отложена** (критерий 5): базовый пользовательский сценарий чтения пакета
(новый человек читает README → разделы → собирает/прошивает по командам).

## Ловушки

1. **Два «корня репозитория»**: `the_blimp` (доки/backlog) и кодовая часть
   `firmware/` — команды в старых доках пишутся от разных каталогов
   (`python3 -m tools.blimpnet` — из `firmware/`; `cmake -S firmware -B build` —
   из корня `the_blimp`). В пакете каждый блок команд помечен явно, откуда
   запускать; при развитии пакета это правило сохранять.
2. **Статусы не копировать**: `roadmap.md` меняется параллельными сессиями
   (например, «Тестов: 16 сьютов» в §0 уже устарело — см. противоречия ниже).
   Пакет ссылается на roadmap, а не воспроизводит его.
3. **Артефакт прошивки — `build-fw/blimp_fc` без суффикса** (не `.elf`):
   пакет пишет правильно, но `firmware/README.md` всё ещё врёт (чужой док).
4. Секреты стенда (`firmware/tools/logs/*.txt`: binding phrase, ESP-NOW) —
   gitignored, в пакет и команды не вставлялись (правило соблюдено).
5. `firmware/third_party/` в этом worktree создан как симлинк на основную
   копию HAL для прогона кросс-сборки — **не коммитить** (в `.gitignore`;
   git-статус чист).

## Найденные противоречия/устаревшести в ЧУЖИХ доках (НЕ правил — решает координатор)

1. **`firmware/README.md`**, схема структуры: `.github/workflows/ci.yml` показан
   внутри `firmware/` — фактически CI в корне репо (`.github/workflows/ci.yml`);
   в схеме отсутствуют `esp/`, `tools/`, `docs/p2p-network.md`, `docs/handoffs/`,
   `sim/sensors/`, `sim/sitl/manual_loop.*`. → править `firmware/README.md`.
2. **`firmware/README.md`**: обещает артефакт `build-fw/blimp_fc.elf` —
   фактически `build-fw/blimp_fc` + `.bin/.hex` (дубль замечания из
   `handoff-ci-coverage-2026-12-11`). → править `firmware/README.md`.
3. **`firmware/README.md`**, раздел «Статус»: драйверы/estimator/control/failsafe
   помечены `[ ]`, хотя реализованы и протестированы (см. roadmap §0).
   → править `firmware/README.md`.
4. **`backlog/roadmap.md`** §0: «Тестов: 16 сьютов» — фактически 25 сьютов ctest
   (2026-12-12). → править roadmap (координатор).
5. **`firmware/tools/README.md`** §6 и **`backlog/fleet-tool.md`** §1:
   реестр `nodes.csv (name,port,busid)` — фактически 4 колонки
   `name,port,busid,host` (см. `nodes.example.csv`, `fleet-ota.md`).
   → править оба дока.
6. **`backlog/fleet-tool.md`** §1 (таблица CLI): нет подкоманд `ota`, `reboot`,
   `web` — они описаны в `fleet-ota.md`/`fleet-web.md`; таблица выглядит полной,
   но устарела. → дополнить таблицу или сослаться.
7. Счётчики тестов в `backlog/fleet-tool.md` («119») и `backlog/fleet-web.md`
  («201») исторические; сейчас fleet 262 + blimpnet 57 = 319. Не противоречие,
   но при правках доков стоит убрать жёсткие числа или обновить.
8. **`firmware/tools/blimpnet/README.md`**: «CLI (из корня репозитория)» —
   команда работает из корня `firmware/` (module `tools.blimpnet`), из корня
   `the_blimp` — нет; термин «корень репозитория» двусмыслен. → уточнить формулировку.
9. **Расхождение safety-ожиданий по таймауту RC** (найдено ревью MAJOR-1):
   критерий приёмки «Kill < 1 с после потери RC» (план MVP,
   [mvp-h743-manual](../../../backlog/mvp-h743-manual.md) §4, этап V2)
   относится к **MicoAir H743 V2** (таймаут ~500 мс на CRSF), а текущая
   прошивка Mamba F722 даёт «потеря RC → Kill» только через
   `BLIMP_RC_TIMEOUT_MS` = **15 с** (`src/blimp_config.h` — временная мера до
   A7; быстрый аварийный стоп — ch5 вниз; номинальный T модели = 15 с —
   [handoff-failsafe-active-standby](handoff-failsafe-active-standby-2026-12-11.md)).
   В пакете различие теперь помечено явно (flight-procedures.md §2–§3, §5).
   Возможные правки чужих док (координатор): явно указать платформу у
   критерия «Kill < 1 с» в mvp-h743-manual и/или зафиксировать в A7/roadmap
   план сокращения `BLIMP_RC_TIMEOUT_MS` (или перехода на контроль линка
   по RSSI/LQ).

## Следующие шаги

1. Координатор: ревью и коммит (Conventional Commits, англ., напр.
   `docs: handover package (handbook) — build/flash/network/flight (#38)`).
2. **Проверка человеком (отложено, критерий 5)**: новый человек читает
   `firmware/docs/handbook/README.md` → разделы, выполняет команды сборки/
   прошивки/сети по чек-листам; результаты/застревания — в этот handoff или
   новый. Плюс железные проверки (стенд/полёты) — делает человек, они в
   пакете помечены как процедуры, но не пройдены агентом.
3. Координатор решает по списку противоречий (выше): какие чужие доки править
   (агенту их править нельзя по правилам задачи).
4. При появлении новых handoff'ов/изменении roadmap — пакет не устаревает
   структурно (ссылки), но новые ловушки стенда стоит добавлять в
   `flashing.md`/`flight-procedures.md` по мере накопления.
