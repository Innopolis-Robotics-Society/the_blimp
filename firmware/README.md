# Прошивка полётного контроллера дирижабля

Прошивка FC автономного дирижабля **с чистого листа** — без ArduPilot, PX4, Betaflight
и других чужих стеков. Подробности решения — [docs/adr/0001-firmware-from-scratch.md](docs/adr/0001-firmware-from-scratch.md).

## Железо

| Узел | Компонент | Комментарий |
|------|-----------|-------------|
| Полётный контроллер | **Mamba F722 APP** (STM32F722) | основной таргет прошивки |
| Моторы | 4 × BLDC через ESC | вывод — DShot |
| Радиоуправление | ELRS RX | протокол — CRSF (UART) |
| Локализация | **1 × UWB-tag** | координаты в помещении |
| Мост UWB + телеметрии | **ESP** (UART + Wi-Fi) | UWB-данные в FC по UART; телеметрия/команды/миссии — MAVLink 2 по Wi-Fi |
| Флот | несколько дирижаблей | SysID 1..N на аппарат (см. `BLIMP_SYSID`) |

### Ключевые изменения спеки (относительно прошлой итерации)

- Ограничения по массе сняты (в разумных пределах) — допускаются дополнительные
  платы (ESP-мост и т.п.).
- **Одна** UWB-метка вместо двух (нос/корма); курс — с IMU/компаса.
- UWB-данные приходят в FC через ESP по UART.
- Прошивка пишется с нуля: попытка построить её на базе библиотек ArduPilot
  (ArduMotorBlimp) провалилась из-за объёма legacy и костылей.

## Структура репозитория

```
firmware/
├── CMakeLists.txt                   # ядро + (при кросс-сборке) цель прошивки
├── cmake/                           # тулчейн arm-none-eabi, цель прошивки
├── dialects/blimp.xml               # MAVLink-диалект v0 (источник истины)
├── scripts/
│   ├── generate_mavlink.py          # генерация C-стека из диалекта (pymavlink)
│   ├── golden_vectors.py            # golden-векторы (кросс-проверка с pymavlink)
│   └── fetch_hal.sh                 # скачивание STM32CubeF7 (не в git)
├── .github/workflows/ci.yml         # CI: сборка, тесты, smoke-запуск sim
├── docs/
│   ├── architecture.md              # архитектура прошивки
│   ├── hardware.md                  # железо, пины, периферия
│   ├── protocol.md                  # протокол борта: MAVLink 2 (диалект)
│   └── adr/
│       ├── 0001-firmware-from-scratch.md
│       ├── 0002-technology-stack.md
│       └── 0003-ground-link-mavlink-wifi.md
├── src/
│   ├── blimp_config.h               # ВСЕ ручки: MCU, тактирование, UART/SPI/пины (переопределяемо через -D)
│   ├── core/                        # чистая логика без HAL (тестируется на хосте)
│   │   ├── mavlink/generated/       # сгенерированный C-стек MAVLink 2 (в git)
│   │   ├── mixer/                   # матрица 4 моторов (готов)
│   │   ├── estimator/               # ориентация + позиция (заготовка)
│   │   ├── control/                 # контур управления (заготовка)
│   │   └── failsafe/                # безопасность (заготовка)
│   ├── board/                       # Mamba F722 APP: тактирование, пины
│   ├── drivers/                     # интерфейсы драйверов (IMU, UART, DShot)
│   └── main.cpp                     # суперцикл
├── sim/                             # SITL: виртуальный дирижабль (хост)
│   ├── physics/                     # физдвижок (скелет — этап 1)
│   └── sitl/main.cpp                # запуск: физика + MAVLink-телеметрия по UDP
└── tests/                           # юнит-тесты ядра (ctest)
```

## Сборка и тесты

```bash
# Тесты ядра на хосте:
cmake -S . -B build && cmake --build build && ctest --test-dir build

# Прошивка (arm-none-eabi-gcc + STM32CubeF7):
./scripts/fetch_hal.sh   # один раз, нужен доступ к GitHub
cmake -B build-fw -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-arm-none-eabi.cmake
cmake --build build-fw   # -> build-fw/blimp_fc.elf
```

## Статус

- [x] Репозиторий создан, новая спека зафиксирована
- [x] Стек выбран: C++20 + STM32 HAL + суперцикл (ADR-0002)
- [x] Скелет прошивки: CMake, тулчейн, суперцикл, linker script (с TODO по MCU)
- [x] Mixer: матрица 4 моторов, тесты
- [x] **Этап 0 плана**: MAVLink-диалект v0 (генерация C-стека, golden-тесты,
  кросс-проверка с pymavlink), скелет `sim/` (запускается, шлёт телеметрию
  по UDP), CI (сборка + тесты + smoke sim)
- [ ] Сборка прошивки проверена на железе (нет сети для скачивания HAL — см. TODO)
- [ ] Уточнить по плате значения в `src/blimp_config.h` (пины, UART, кварц, MCU)
- [ ] Стек MAVLink 2 (диалект v0), golden-тесты — этап 0 плана
- [ ] Драйверы: IMU, CRSF (ELRS), DShot, UART к ESP-мосту
- [ ] Estimator (ориентация + позиция), control (PID, position hold)
- [ ] Failsafe: таймауты, деградация по батарее
