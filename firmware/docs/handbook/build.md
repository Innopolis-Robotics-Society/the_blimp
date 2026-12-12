# Сборка

Хост-тесты, кросс-сборка прошивки FC, симулятор, CI. Эталонные команды —
[.github/workflows/ci.yml](../../../.github/workflows/ci.yml) (то, что зелёное
в CI, должно собираться и локально).

## Окружение (воспроизведение)

| Компонент | Версия / источник |
|---|---|
| ОС | Linux (стенд — WSL2 + usbipd для USB-железа) |
| CMake + гостевой компилятор | стандартные пакеты (хостовая сборка) |
| Тулчейн ARM | `gcc-arm-none-eabi` **13.2.1** (пин; CI падает с понятным сообщением при дрейфе) + `libnewlib-arm-none-eabi`, `libstdc++-arm-none-eabi-newlib` |
| Python | 3.12; зависимости — [firmware/requirements.txt](../../requirements.txt): `python3 -m pip install -r firmware/requirements.txt` (pymavlink, pytest, esptool, pyserial) |
| HAL STM32 | STM32CubeF7 **v1.18.0** в `firmware/third_party/` (не в git): `./firmware/scripts/fetch_hal.sh` (один раз, нужна сеть) |

Прочее для железа/инструментов: `dfu-util` (прошивка FC),
ESP-IDF v5.5.x (прошивка ESP-узлов, см. [network.md](network.md)),
esptool (есть в requirements; на стенде — `/home/daniyar/blimp-workspace/blimp-tools-venv/bin/esptool`).

## Хост: сборка + тесты ядра

```bash
cmake -S firmware -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure   # 25 сьютов (tests/), свой harness tests/test_framework.hpp
```

Эквивалент из каталога `firmware/`: `cmake -S . -B build && …` (как в
[firmware/AGENTS.md](../../AGENTS.md)). Тесты покрывают ядро (`src/core/`),
физическую модель и сенсоры сима, SITL-ручной контур (см.
[architecture.md](../architecture.md)).

## Симулятор (SITL)

```bash
./build/sim/blimp_sim --seconds 1                  # smoke, как в CI
./build/sim/blimp_sim --seconds 5 --arm --forward 1 --yaw 0.3   # «полёт от ручек»
```

Опции: `--sysid N --port P --seconds S --roll/--pitch/--forward/--yaw V --arm`.
Телеметрия — MAVLink по UDP (`udp://127.0.0.1:14550`). Принцип «виртуальный
дирижабль — та же прошивка»: в симе исполняется ядро `src/core/` —
[software-plan.md](../../../backlog/software-plan.md) §1.

## Хост: тесты Python-инструментов

```bash
python3 -m pytest firmware/tools/blimpnet/tests firmware/tools/fleet/tests
# 319 passed: blimpnet 57 + fleet 262 (каталоги целиком — параллельные ветки добавляют свои)
```

## Кросс-сборка прошивки FC (arm-none-eabi)

```bash
./firmware/scripts/fetch_hal.sh    # один раз; см. «Ловушки» про сабмодули
cmake -S firmware -B firmware/build-fw -DCMAKE_TOOLCHAIN_FILE="$PWD/firmware/cmake/toolchain-arm-none-eabi.cmake"
cmake --build firmware/build-fw    # -> firmware/build-fw/blimp_fc (.bin, .hex) и blimp_blinky.bin
```

Из каталога `firmware/` (как в [tools/README.md](../../tools/README.md)):
`cmake -B build-fw -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-arm-none-eabi.cmake`.

**Артефакты** (в `firmware/build-fw/`): `blimp_fc` (ELF, без суффикса!),
`blimp_fc.bin` (~68 КБ), `blimp_fc.hex`, аварийная `blimp_blinky.bin` (см.
[flashing.md](flashing.md)). Далее — заливка: [flashing.md](flashing.md).

## CI

Три job'а на каждый push/PR ([ci.yml](../../../.github/workflows/ci.yml),
имена стабильны — на них branch protection):

| Job | Что гоняет |
|---|---|
| `host-build-and-tests` | хостовая сборка + `ctest` + smoke `blimp_sim --seconds 1` |
| `python-tool-tests` | `pytest firmware/tools/blimpnet/tests firmware/tools/fleet/tests` |
| `cross-build-f722` | кросс-сборка прошивки (тулчейн 13.2.1 с guard'ом версии, кэш HAL) |

## Ловушки сборки

- **`fetch_hal.sh` не инициализирует сабмодули STM32CubeF7**: после скачивания
  `Drivers/STM32F7xx_HAL_Driver` и `Drivers/CMSIS/Device/ST/STM32F7xx` могут
  быть пусты → кросс-сборка падает `Cannot find source file: .../system_stm32f7xx.c`.
  Лечение (проверено): `git -C firmware/third_party/STM32CubeF7 submodule update
  --init --depth 1 Drivers/STM32F7xx_HAL_Driver Drivers/CMSIS/Device/ST/STM32F7xx`
  (см. [handoff-gyro-bias-calibration](../handoffs/handoff-gyro-bias-calibration-2026-12-11.md), ловушка 1).
- **8 линкерных warning'ов newlib** (`_close/_lseek/_read/_write is not
  implemented`) — заглушки `--specs=nosys.specs`, не наш код; warnings
  компиляции проекта — 0, это норма (см.
  [handoff-ci-coverage](../handoffs/handoff-ci-coverage-2026-12-11.md)).
- **`firmware/third_party/` в git не входит** (`.gitignore`) — не коммитить.
  В рабочих деревьях агентов часто — симлинк на основную копию HAL — тоже не коммитить.
- Корневой `.gitignore` не игнорирует `build/`, `build-fw/`, `.venv/` — в коммит их не захватывать.
- Тесты — только через `tests/test_framework.hpp` (`TEST`, `CHECK`, `CHECK_NEAR`),
  без gtest; регистрация — `add_blimp_test(test_…)` в
  [tests/CMakeLists.txt](../../tests/CMakeLists.txt) (см. [firmware/AGENTS.md](../../AGENTS.md)).

## Сборка ESP-узлов

Отдельно (ESP-IDF), см. [network.md](network.md) и
[firmware/esp/README.md](../../esp/README.md).
