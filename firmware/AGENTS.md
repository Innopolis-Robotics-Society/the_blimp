# AGENTS.md — контекст для AI-агентов в этом репозитории

Прошивка полётного контроллера дирижабля **с нуля** (C++20 + STM32 HAL + суперцикл)
и SITL-симулятор того же ядра. Дизайн-документы — в `../backlog/software-plan.md`
и `docs/` (см. указатели ниже).

## ⛔ Старые решения — НЕ использовать

Проект имеет **прошлые итерации** (ArduPilot-стек, курсовые swp/capstone). Они
удалены из рабочей области; их код копировать и на него ориентироваться НЕЛЬЗЯ:

- `Innopolis-Robotics-Society/the_blimp_swp`, `Innopolis-Robotics-Society/the_blimp_capstone` (старые курсы, есть на GitHub)
- `DaniK-51/ArduMotorBlimp`, `ArduPilot/ardupilot` (заброшенный форк ArduPilot)

Единственный источник истины — этот репозиторий и `../backlog/`. Прежде чем
придумывать API — прочитай существующие заголовки `src/core/`.

## Структура

- `src/core/` — чистая логика без HAL/ОС (ядро: estimator, control, mixer, failsafe, mavlink, rc) — тестируется на хосте
- `src/board/`, `src/drivers/` — железо (только для прошивки)
- `src/main.cpp` — суперцикл (интеграционный слой, логики не добавлять)
- `sim/` — SITL: физика (`sim/physics`), сенсоры, запуск (`sim/sitl`)
- `tests/` — юнит-тесты; свой harness `tests/test_framework.hpp` (без gtest!)
- `tools/` — bench-обвязка железа (bench.py, radio.py, elrs_mod.py, flash.sh)
- `dialects/blimp.xml` — MAVLink-диалект (генерация: `scripts/generate_mavlink.py`)

## Сборка и тесты

```bash
cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure
```

Сборка прошивки (кросс) — отдельно, см. `README.md`; для задач логики не нужна.

## Правила кода

- C++20; в прошивке `-fno-exceptions -fno-rtti`; без динамической памяти в контурах.
- `src/core/` не включает HAL/POSIX/stdio — только стандартная библиотека.
- Тесты — через `tests/test_framework.hpp` (`TEST(name)`, `CHECK`, `CHECK_NEAR`).
- Всё предупреждения-чисто: `-Wall` без warnings.
- Ручки конфигурации — только в `src/blimp_config.h` (дефайны с `#ifndef`).
  Область правила — прошивка FC; ESP-узел (`esp/`) — в `esp/main/Kconfig.projbuild`,
  общее ядро blimpnet — дефолты `NetConfig` (см. `docs/p2p-network.md`).
- Именование: snake_case файлы/функции, `kConst` константы.

## Указатели

- Архитектурный принцип полной наблюдаемости/управляемости параметров →
  `docs/adr/0005-full-parameter-observability.md` (обязателен для новых модулей).
- Задачи/этапы/приёмка → `../backlog/software-plan.md` (§3 компоненты, §4 этапы)
- Модули и потоки данных → `docs/architecture.md`
- MAVLink-диалект, каналы связи → `docs/protocol.md`
- Железо и пины → `docs/hardware.md` + `src/blimp_config.h`

## Параллельная работа агентов (важно!)

Несколько агентов могут работать в этом репозитории одновременно:

- трогай ТОЛЬКО файлы своей задачи;
- **никаких git-операций** (не коммить, не add, не переключай ветки) — результат
  оставляй в рабочем дереве, коммитит координатор;
- не рефактори чужой код и не меняй `tests/CMakeLists.txt` больше одной строки
  (регистрация своего теста: `add_blimp_test(test_имя)`).
