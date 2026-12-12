# Handoff: хендовер-пакет документации (issue #38) — 2026-12-12

Ветка `task/38-handoff-docs`. Пакет создан в рабочем дереве, **НЕ закоммичен**
(git-операции — координатор).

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

## Точка остановки

Пакет готов и согласован с репо; все прогоны зелёные (см. выше и финальный
отчёт). Ждёт: (1) ревью/коммит координатором, (2) проверка человеком — явно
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
