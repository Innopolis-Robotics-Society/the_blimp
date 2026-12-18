# Handoff: CI — fleet/blimpnet-тесты + кросс-сборка (issue #36) — 2026-12-11

Ветка `task/36-ci-coverage`, работа НЕ закоммичена (git-операции — координатор).

## Fix-итерация: падение CI в job `cross-build-f722`

**Факт**: после push координатором первый реальный ран GitHub Actions упал
в job `cross-build-f722`:

```
CMake Error at cmake/firmware.cmake:41 (add_executable):
  Cannot find source file:
    .../firmware/third_party/STM32CubeF7/Drivers/CMSIS/Device/ST/STM32F7xx/Source/Templates/system_stm32f7xx.c
  No SOURCES given to target: blimp_fc
```

**Причина**: `fetch_hal.sh` делал sparse-клон STM32CubeF7 (только `Drivers/`),
но не поднимал git-сабмодули самого STM32CubeF7. В его `.gitmodules`:
`Drivers/STM32F7xx_HAL_Driver` (stm32f7xx_hal_driver, пин v1.3.4) и
`Drivers/CMSIS/Device/ST/STM32F7xx` (cmsis_device_f7, пин v1.2.11) — оба
сабмодули; без `git submodule update --init` их каталоги пустые. Старый guard
(`[ -d "$DEST/Drivers" ]`) этого не ловил: каталог `Drivers/` существует и при
пустых сабмодулях. Локально кросс-сборка была зелёной, потому что в
`the_blimp/firmware/third_party` сабмодули были подняты вручную (локальная
копия — не результат работы скрипта). Тот же баг описан в handoff задачи #13.

**Фикс** (`firmware/scripts/fetch_hal.sh`; единственное изменение кода в этой
итерации):

- guard переписан на ФАЙЛЫ-маяки (`Inc/stm32f7xx_hal.h`, `Src/stm32f7xx_hal.c`,
  `system_stm32f7xx.c`, `gcc/startup_stm32f722xx.s`, `CMSIS/Include/core_cm7.h`)
  — пустые каталоги больше не считаются «скачано»;
- после sparse-checkout поднимаются ТОЛЬКО нужные сабмодули:
  `git submodule update --init --depth 1 Drivers/STM32F7xx_HAL_Driver Drivers/CMSIS/Device/ST/STM32F7xx`
  (BSP-сабмодули не трогаем; GitHub отдаёт пиновые SHA shallow-фетчем —
  проверено отдельным пробом; при неудаче — fallback на полный фетч);
- сломанное состояние чинится, а не пропускается: каталог без `.git` —
  пересоздание; `.git` есть, а файлов нет — докрутка сабмодулей;
- после загрузки — контроль файлов-маяков, при расхождении exit 1 с перечнем.

**`ci.yml`**: перепроверен, менять не потребовалось: шаг «Fetch HAL» идёт после
`actions/cache`; ключ кэша — `hash(fetch_hal.sh)`, поэтому фикс инвалидирует
старый (сломанный) кэш; под восстановленным кэшем guard выходит только при
полностью целом состоянии, иначе чинит его. Кэш сохраняет `.git` и
`.git/modules` сабмодулей внутри `firmware/third_party/STM32CubeF7`
(gitdir-ссылки относительные) — восстановление кэша прозрачно для сабмодулей.

**Как проверено** (временные деревья `/tmp/hal-verify-*`, third_party —
скачиваемый скриптом, НЕ симлинк; выводы — ниже по тексту):

1. *Репро CI-бага*: свежее дерево + старая логика (sparse-клон без сабмодулей)
   -> каталог `STM32F7xx_HAL_Driver` пуст (0 записей), `system_stm32f7xx.c` НЕТ,
   cmake configure падает с ТОЙ ЖЕ ошибкой, что в CI.
2. *Ремонт*: новый `fetch_hal.sh` поверх этого сломанного состояния -> guard НЕ
   вышел рано, поднял оба сабмодула на пинах (`52e4aad` / `e879045`), кросс-сборка
   ОК (`blimp_fc.bin/.hex`); повторный запуск -> «STM32CubeF7 уже скачан».
3. *Чистый лист*: свежее дерево БЕЗ third_party -> скрипт сам клонирует
   STM32CubeF7 + сабмодули -> кросс-сборка ОК.
4. *Восстановленный кэш*: копия скачанного third_party в свежее дерево (модель
   `actions/cache`) -> guard «уже скачан» -> кросс-сборка ОК.

Во всех сборках — те же 8 линкерных warnings newlib nosys (см. «Ловушки»),
warnings компиляции — 0.

## Что сделано

### `.github/workflows/ci.yml` (переработан; в fix-итерации не менялся)

Критерий 1 выполняется: при каждом push/PR крутятся (а) хостовая сборка + все
C++ тесты `ctest`, (б) Python-тесты `firmware/tools/blimpnet/tests` +
`firmware/tools/fleet/tests`, (в) кросс-сборка прошивки (arm-none-eabi, F722).

Изменения относительно прежнего YAML (всё проверено локальным прогоном):

- **Стабильные job-имена** для branch protection (явные `name:`, не job-id):
  `host-build-and-tests`, `python-tool-tests`, `cross-build-f722`
  (раньше check-имена были просто `host`/`python`/`cross`).
- **`runs-on: ubuntu-24.04`** вместо `ubuntu-latest` во всех job'ах — фиксированный
  образ раннера, а значит фиксированный архив тулчейна.
- **Пин версии тулчейна**: `gcc-arm-none-eabi` ставится из архива ubuntu-24.04,
  шаг явно проверяет `arm-none-eabi-gcc -dumpversion == 13.2.1` и падает с
  понятным сообщением при дрейфе версии (обновлять пин — осознанно). Точное
  пинирование версии apt-пакета (`pkg=версия`) намеренно не используется —
  ломается при любом обновлении пакета в архиве.
- **newlib/libstdc++ ставятся явно**: `libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib`
  (иначе линковка `--specs=nano.specs` падает, если Recommends отключены).
- **Кэширование HAL**: `actions/cache@v4` на `firmware/third_party/STM32CubeF7`,
  ключ `stm32cubef7-${{ hashFiles('firmware/scripts/fetch_hal.sh') }}`
  (внутри скрипта пин `CUBE_TAG=v1.18.0`). Намеренно **без restore-keys**:
  иначе после смены тега из кэша восстановился бы старый HAL, и идемпотентный
  `fetch_hal.sh` пропустил бы загрузку. При cache-hit шаг не ходит в сеть.
- **Кэш pip** в python-job (`setup-python`: `cache: pip`,
  `cache-dependency-path: firmware/requirements.txt`).
- pytest запускается каталогами (generic, без перечисления имён тестов —
  параллельные ветки добавляют свои тесты).
- Smoke `blimp_sim --seconds 1` оставлен в host-job (работает).
- Тулчейн/действия: `actions/checkout@v4`, `actions/setup-python@v5`,
  `actions/cache@v4` (major-теги; SHA-пины — опциональное усиление, см. ниже).
- Мёртвых шагов и дублей в YAML нет (каждый шаг прогнан локально).
- `firmware/requirements.txt` не менялся — версии уже закреплены
  (pymavlink==2.4.49, pytest==7.4.4, esptool==5.7.0, pyserial==3.5).
- `firmware/scripts/fetch_hal.sh` — переписан в fix-итерации (сабмодули
  STM32CubeF7 + guard по файлам-маякам), см. раздел выше.

### Мелкие фиксы тестов (4 теста падали и локально, и в CI)

- `firmware/tools/fleet/tests/fixtures/golden_settings_nvs.bin` — **добавлена в
  дерево** golden-фикстура NVS (24 КБ, byte-идентичность с `nvs_image.build_image`
  проверена). Файл существовал только в локальной копии репо и не попадал в git
  из-за маски `*.bin` в `firmware/.gitignore`.
  Падали: `test_nvs_image.py::TestGolden::test_byte_identical_to_official_generator`,
  `test_nvs_image.py::TestGolden::test_golden_parses_back`.
- `firmware/.gitignore` — добавлена одна строка-исключение
  `!tools/fleet/tests/fixtures/*.bin`, чтобы фикстуру можно было закоммитить
  (иначе `git add` её не берёт). Больше .gitignore не трогал.
- `firmware/tools/fleet/tests/test_cli.py::TestBuildSettings::test_defaults_with_secret` и
  `firmware/tools/fleet/tests/test_db_params.py::TestSecret::test_load_secret_default_file`
  — падали с `FileNotFoundError`: читали реальный
  `firmware/tools/logs/espnow-secret.txt`, которого в git нет (`tools/logs/`
  игнорируется) и в CI не будет. Тесты сделаны герметичными: секрет пишется во
  временный файл, путь подменяется через `mock.patch.object(db_params,
  "DEFAULT_SECRET_FILE", ...)`; проверяемое поведение (загрузка/валидация
  секрета из файла по умолчанию) сохранено.

## Прогон команд CI локально (в порядке workflow, с чистых build-каталогов)

Локально: Python 3.12.3 (`.venv`, т.к. системный python — PEP 668;
в CI это `setup-python`), arm-none-eabi-gcc 13.2.1 (ubuntu noble
`gcc-arm-none-eabi 15:13.2.rel1-2` — тот же архив, что у `ubuntu-24.04` раннера),
HAL — `firmware/third_party` (симлинки на основную копию).

```bash
# job host-build-and-tests
cmake -S firmware -B build -DCMAKE_BUILD_TYPE=Debug && cmake --build build
#   -> BUILD OK, compile warnings: 0
ctest --test-dir build --output-on-failure
#   -> 100% tests passed, 0 tests failed out of 18
./build/sim/blimp_sim --seconds 1
#   -> blimp_sim: SysID=1, telemetry udp://127.0.0.1:14550 / blimp_sim: done

# job python-tool-tests
python -m pip install -r firmware/requirements.txt   # все already satisfied
python -m pytest firmware/tools/blimpnet/tests firmware/tools/fleet/tests
#   -> 319 passed in 32.50s

# job cross-build-f722
ver="$(arm-none-eabi-gcc -dumpversion)"; test "$ver" = "13.2.1"   # guard из CI
#   -> arm-none-eabi-gcc 13.2.1 OK
cmake -S firmware -B build-fw -DCMAKE_TOOLCHAIN_FILE="$PWD/firmware/cmake/toolchain-arm-none-eabi.cmake" && cmake --build build-fw
#   -> OK; артефакты: build-fw/blimp_fc (ELF), blimp_fc.bin (67400), blimp_fc.hex (189573)
```

Итог: все три job'а зелёные; warnings компиляции — 0 (хост) и 0 (кросс,
см. ловушки про линкерные newlib-заглушки).

## Точка остановки

Критерии 1–4 выполнены, fix-итерация по падению CI внесена и проверена
(репро + чистый лист). Рабочее дерево содержит изменения (список ниже),
коммит/merge/push — координатор. Изменённые/новые файлы:

- `.github/workflows/ci.yml` (переработан; в fix-итерации не менялся)
- `firmware/scripts/fetch_hal.sh` (fix-итерация: сабмодули STM32CubeF7 +
  guard по файлам-маякам)
- `firmware/.gitignore` (+1 строка-исключение)
- `firmware/tools/fleet/tests/fixtures/golden_settings_nvs.bin` (новый, бинарный)
- `firmware/tools/fleet/tests/test_cli.py` (герметизация теста секрета)
- `firmware/tools/fleet/tests/test_db_params.py` (герметизация теста секрета)
- `firmware/docs/handoffs/handoff-ci-coverage-2026-12-11.md` (этот файл)

## Ловушки

- **Сабмодули STM32CubeF7 — главная ловушка**: каталоги
  `Drivers/STM32F7xx_HAL_Driver` и `Drivers/CMSIS/Device/ST/STM32F7xx` пустые,
  пока не выполнены `git submodule update --init`; наличие каталога `Drivers/`
  НЕ признак готовности (поэтому guard — по файлам-маякам). Признаки бага:
  `Cannot find source file ... system_stm32f7xx.c`, `No SOURCES given to target`.
- **8 линкерных warnings** при кросс-линке: `_close/_lseek/_read/_write is not
  implemented and will always fail` — заглушки newlib `--specs=nosys.specs`, не
  наш код (warnings компиляции — 0). Чинится в коде прошивки (свои syscall-
  заглушки) — вне области этой задачи, не трогал. Осознанно не добавлял `-Werror`
  на линковку из-за них.
- **Кросс-линк требует newlib и libstdc++** для arm-none-eabi: в CI ставлю
  пакеты явно (не через Recommends) — при `APT::Install-Recommends=false` прежний
  шаг `apt-get install gcc-arm-none-eabi` дал бы падение линковки.
- **Пин тулчейна** — по upstream-версии `13.2.1` (guard в шаге установки), а не
  по версии apt-пакета: security-пересборки ubuntu меняют ревизию пакета, но не
  версию GCC. При выходе нового тулчейна guard упадёт явно — обновить строку
  пина в `ci.yml` осознанно.
- **`firmware/third_party`** в этом worktree — каталог с локальными симлинками на
  основную копию (HAL в git не входит). Не коммитить (в `.gitignore` уже
  покрыто). ВАЖНО: зелёная локальная кросс-сборка через симлинк НЕ доказывает
  корректность `fetch_hal.sh` — проверяйте в чистом дереве (как в fix-итерации).
- **Корень репо**: `build/`, `build-fw/`, `.venv/` НЕ игнорируются (корневой
  `.gitignore` пуст) — не коммитить. Предложение координатору: добавить их в
  корневой `.gitignore` (я корневые файлы не трогаю).
- **push + pull_request** дают два прогона для веток с открытым PR — оставлено
  осознанно (критерий: «при КАЖДОМ push/PR»). Убрать дубли можно только
  ограничением `push: branches: [main]`, но это формально сужает «каждый push».
- **Не мой артефакт**: в рабочем дереве есть незакоммиченный каталог
  `firmware/build-fw-gate/` (полная кросс-сборка; CMakeCache указывает на это
  worktree) — создан вне моей сессии, предположительно диагностической сборкой
  координатора. Не трогал; НЕ коммитить (build-мусор, воспроизводится).
- `firmware/README.md` обещает артефакт `build-fw/blimp_fc.elf`, фактически
  CMake кладёт `build-fw/blimp_fc` (без суффикса) + `.bin/.hex` — мелкое
  расхождение доков, вне зоны задачи.
- Действия закреплены по major-тегам (`checkout@v4`, `setup-python@v5`,
  `cache@v4`); для жёсткости можно перевести на SHA-пины (опционально).
- В `hashFiles('firmware/scripts/fetch_hal.sh')` намеренно не добавлял
  restore-keys (см. «что сделано»): точное совпадение ключа — требование
  корректности пина HAL.

## Следующие шаги

1. Координатор: закоммитить изменения (Conventional Commits, напр.
   `ci: fleet/blimpnet tests + pinned cross-build in mandatory pipeline` +
   `fix(scripts): fetch_hal.sh — init STM32CubeF7 submodules, file-based guard`;
   обязательно включить бинарную фикстуру `golden_settings_nvs.bin` и строку
   исключения в `firmware/.gitignore`) и запушить ветку `task/36-ci-coverage`.
2. **Отложено (делает координатор)**: фактический прогон GitHub Actions после
   push ветки — проверить, что все три job'а зелёные. Первый ран упал в
   `cross-build-f722` (см. «Fix-итерацию») — после этого фикса повторный прогон
   должен быть зелёным (первый запуск заново скачает HAL с сабмодулями и
   сохранит их в кэш).
3. Настроить branch protection на check-имена: `host-build-and-tests`,
   `python-tool-tests`, `cross-build-f722`.
4. Опционально (вне задачи): syscall-заглушки newlib (убрать 8 линкерных
   warnings); SHA-пины actions; правка `firmware/README.md` (имя артефакта
   прошивки); записать `build/`, `build-fw/`, `.venv/` в корневой `.gitignore`.
5. Проверка на железе не относится к этой задаче (CI/инструменты) — не
   выполнялась и не требуется для критериев #36.
