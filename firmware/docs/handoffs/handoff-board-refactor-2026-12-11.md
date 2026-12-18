# Handoff: рефакторинг board_mamba_f722_app.cpp на модули (issue #14) — 2026-12-11

Ветка: `task/14-board-refactor`. Работа в рабочем дереве, НЕ закоммичена
(git-операции — координатор).

## Что сделано

`firmware/src/board/board_mamba_f722_app.cpp` (527 строк, всё вперемешку)
разложен на модули по ответственности. Карта «что куда ушло»:

| Модуль | Содержимое (перенесено из board_mamba_f722_app.cpp) |
|---|---|
| `board/clocks.hpp/.cpp` | тактирование: `clocks_to_hsi()` («чистый» HSI-старт), `system_clock_config()` (PLL/HSE/over-drive/CLK48), `apb_prescaler()` (статический helper) |
| `board/pins.hpp/.cpp` | пины периферии: `gpio_clock_enable()`, `uart_pins_init()`, `dshot_pins_init()`, `imu_spi_pins_init()`, `gpio_out_pin()` (статический helper) |
| `board/usb_pins.hpp/.cpp` | пины USB OTG FS: `usb_pins_init()` (DM/DP, AF, без подтяжек) |
| `board/dfu.hpp/.cpp` | DFU-переход: `jump_to_system_bootloader()` (VTOR на system memory, прыжок), магия `.noinit` (`g_boot_magic_a/b`, `kBootMagicA/B`, `kSysMemBase`) + новый API `dfu_boot_request()` / `dfu_boot_take()` |
| `board/led.hpp/.cpp` | LED-индикация: `led_blink()`, `led_toggle()`, `led_set()`, `led_delay()`/`led_write()` (статические), `boot_stage_marker()` (constructor, поиск индикации на старте) |
| `board/watchdog.hpp/.cpp` | IWDG: `watchdog_init()`, `watchdog_kick()` |
| `board/board_mamba_f722_app.cpp` | осталась оркестрация (~130 строк): `init()` (гигиена «грязного» старта, HAL_Init, диагностика, порядок инициализации), `reboot()`, `reboot_to_bootloader()` |

- `board/boot_diag.*` (диагностика/флеш-карман) — НЕ трогался, роль не дублируется.
- `board/board.hpp` — публичный фасад: добавлена карта модулей, заголовки
  модулей `led/pins/watchdog` агрегируются include-ами (объявления перенесены
  туда вместе с doc-комментариями). **Публичный API для main.cpp и
  `src/drivers/**` не изменился** — эти файлы не тронуты.
- `cmake/firmware.cmake` — в список исходников прошивки добавлены 6 новых .cpp.
- `src/board/diag_kind.h` — исправлена устаревшая ссылка в комментарии
  («blinks по kind, Error_Handler» — это `boot_diag.cpp`, не board-файл).
- Из `board_mamba_f722_app.cpp` удалён неиспользуемый `#include "board/diag_kind.h"`
  (ни одного `BLIMP_FAULT_*` в файле не было и раньше).

### Изменения логики (единственные, всё остальное перенесено дословно)

1. Проверка/сброс DFU-магии в `init()` инлайном → вызов `dfu_boot_take()`
   (проверка + сброс магии одноразово; порядок «сбросить магию — прыгнуть» —
   тот же).
2. Запись магии в `reboot_to_bootloader()` → вызов `dfu_boot_request()`
   (те же две записи в том же порядке, затем `__DSB(); reboot();` — как было).
3. `gpio_out_pin()` (статический, теперь в pins.cpp) зовёт
   `blimp::board::gpio_clock_enable(port)` с квалификацией — helper перестал
   быть статическим своего TU.

Диф по кодовым строкам (без комментариев/пробелов) между старым файлом и
набором новых — только эти пункты плюс include/namespace-обвязка.

## Точка остановки

Задача выполнена целиком. Проверки (чистая пересборка с нуля):

- хост: `cmake -S . -B build && cmake --build build && ctest --test-dir build`
  — 0 warnings, **18/18 тестов Passed**;
- кросс-сборка прошивки:
  `cmake -B build-fw -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-arm-none-eabi.cmake && cmake --build build-fw`
  — успешно, **0 warnings от кода проекта**; 8 линкерных заметок newlib nosys
  (`_close/_lseek/_read/_write not implemented`) — существовали ДО рефакторинга
  (baseline-сборка давала те же 8);
- символы проверены: `g_boot_magic_a/b` по-прежнему в `.noinit`,
  `boot_stage_marker` — конструктор на месте (nm/readelf/objdump);
- `tests/CMakeLists.txt`, `src/core/**`, `sim/**`, `src/main.cpp`,
  `src/drivers/**` — не тронуты.

## Ловушки

- **Статический стейт между бывшими секциями файла** (главная ловушка задачи):
  `g_boot_magic_a/b` (`.noinit`, магия отложенного входа в DFU) была общей для
  `init()` и `reboot_to_bootloader()`. Теперь это состояние модуля
  `board/dfu.cpp`, обмен — только через `dfu_boot_request()`/`dfu_boot_take()`.
  Прочий прежний «общий» стейт — только helper-функции:
  - `gpio_clock_enable()` — общий для pins и usb_pins: объявлен в `board/pins.hpp`;
  - `clocks_to_hsi()` — общий для clocks и dfu (прыжок в system memory требует
    «чистых» часов, AN2606 §4.1): объявлен в `board/clocks.hpp`.
- `system_clock_config()` по-прежнему вызывает `led_blink(1)` («стадия:
  тактирование поднято») — межмодульный вызов через публичный API, сохранён
  как был.
- Размер образа: text +60 байт (64356 → 64416) — вызовы между TU вместо
  статических функций (сборка без LTO); на поведение не влияет.
- `firmware/third_party` (симлинк на основную копию HAL для кросс-сборки в
  worktree) НЕ попадает под `.gitignore` (паттерн `third_party/` со слэшем не
  матчит симлинк) — **НЕ КОММИТИТЬ** (в git он и не хранится).
- `board.hpp` теперь транзитивно включает `<stm32f7xx_hal.h>` через
  `board/pins.hpp` (в интерфейсе есть `GPIO_TypeDef`). Потребители (main.cpp,
  драйверы) — и так HAL-код; хост-сборку это не затрагивает (board в хост-
  таргеты не входит).
- Чужих багов при разборе не замечено.

## Следующие шаги

- Координатор: закоммитить изменения (Conventional Commits, например
  `refactor(board): split board_mamba_f722_app.cpp into modules (#14)`),
  НЕ захватывая `firmware/third_party`.
- **Отложено (нужен человек/стенд)**: проверка на железе — старт, морги
  стадий (слоты 1..6), аварийный уход в DFU после fault/IWDG
  (`tools/boot_test.sh --fault`), отложенный вход в DFU (`reboot_to_bootloader`
  по MAVLink), кормление IWDG в цикле. Логика не менялась, но после
  рефакторинга интеграционный прогон стенда полезен.
- Юнит-тесты для board-слоя невозможны на хосте (код завязан на STM32 HAL,
  в хост-таргеты не собирается; `tests/**` — вне области задачи) — верификация
  «поведение не менялось» = диф по коду (см. выше) + зелёный прогон
  существующих 18 тестов + чистая кросс-сборка без warnings.
