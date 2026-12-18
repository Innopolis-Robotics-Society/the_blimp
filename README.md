# 🎈 The Blimp — флот автономных дирижаблей в помещении

**Ветка Кита для Mamba MK4 F722 APP.** [Состояние платы и план переноса](firmware/docs/handoffs/handoff-mamba-whale-2026-12-18.md) · [Архив MicoAir](https://github.com/Innopolis-Robotics-Society/the_blimp_capstone/tree/archive/micoair-h743)

Стендовая версия. На борту реализованы четыре однонаправленных выхода,
ход и поворот. Центр RC3 задаёт половину диапазона команды. Старый пульт
и геймпад требуют адаптации. Удержание позиции и миссии пока проверялись
в симуляторе. До проверки нейтрали и остановки по потере связи проводите
испытания без силовой части.

[![CI](https://github.com/Innopolis-Robotics-Society/the_blimp/actions/workflows/ci.yml/badge.svg)](https://github.com/Innopolis-Robotics-Society/the_blimp/actions/workflows/ci.yml)
![Tests](https://img.shields.io/badge/tests-38%20C%2B%2B%20%2B%20586%20python-green)
![C++20](https://img.shields.io/badge/C%2B%2B-20-blue)
![MAVLink](https://img.shields.io/badge/protocol-MAVLink%202%20%2B%20blimpnet-blue)

Прошивка полётного контроллера **с чистого листа** (без ArduPilot/PX4/Betaflight),
P2P-сеть устройств **blimpnet**, SITL-симулятор того же ядра, дашборд флота и
web-конфигуратор борта. Всё, что летает, — проверяется в симе и на стенде до полётов.

```
          ┌── борт №1 ──┐                    ┌── борт №2 ──┐
 пульт ──►│ ELRS → FC ═══╪══ UART ═══ ESP ═══╪═════════════╪── ESP ──┐
  (RC)    │   (наша      │   blimpnet         │  ESP-NOW    │  (борт) │
          │   прошивка)  │                    │             │         │
          └──────────────┘                    └─────────────┘         ▼
                                                   ESP (база) ── USB ── RP5
                                                        │                 │
                                                        └──── blimpnet ───┘
                                                    дашборд флота + конфигуратор FC
```

## Что внутри

| Компонент | Что это | Где |
|---|---|---|
| **Прошивка FC** | C++20 + STM32 HAL, суперцикл: estimator / control (PID) / mixer / failsafe / DShot / MAVLink / blimpnet | [`firmware/src/`](firmware/src/) |
| **blimpnet** | P2P-сеть: flood+TTL, ACK, фрагментация, next-hop, QoS, time sync, RPC-auth (v1) | [`firmware/src/core/net/`](firmware/src/core/net/), [`docs/p2p-network.md`](firmware/docs/p2p-network.md) |
| **SITL-симулятор** | Виртуальный дирижабль исполняет **то же ядро**: 6-DOF физика, сенсоры, сценарии failsafe/hold/миссий/флота | [`firmware/sim/`](firmware/sim/) |
| **Прошивка ESP-узлов** | blimpnet-роутер, UART-мост FC↔эфир, OTA-приём, консоль, LED-статус | [`firmware/esp/`](firmware/esp/) |
| **fleet** | CLI стенда: doctor/discover/flash/provision/monitor/link-test/ota + web-дашборд флота | [`firmware/tools/fleet/`](firmware/tools/fleet/) |
| **fcweb** | Web-конфигуратор борта «как Betaflight»: setup / receiver / sensors / motors / параметры / CLI, транспорты **USB и blimpnet** | [`firmware/tools/fcweb/`](firmware/tools/fcweb/) |
| **HIL** | Стендовые логи → replay через сим → сверка sim vs real | [`firmware/tools/hil/`](firmware/tools/hil/) |

## Быстрый старт

```bash
# тесты ядра и симулятора
cmake -S firmware -B build && cmake --build build && ctest --test-dir build --output-on-failure

# smoke симулятора
./build/sim/blimp_sim --seconds 1

# python-инструменты
python3 -m pytest firmware/tools/blimpnet/tests firmware/tools/fleet/tests firmware/tools/fcweb/tests -q

# кросс-сборка прошивки FC (arm-none-eabi)
./firmware/scripts/fetch_hal.sh
cmake -B build-fw -DCMAKE_TOOLCHAIN_FILE=firmware/cmake/toolchain-arm-none-eabi.cmake -S firmware && cmake --build build-fw
```

Web-интерфейсы: `python3 -m firmware.tools.fleet web` (дашборд флота),
`python3 -m firmware.tools.fcweb` (конфигуратор борта, `--transport usb|blimpnet`).

## Документация

| Документ | О чём |
|---|---|
| 📖 **[Хендовер-пакет](firmware/docs/handbook/README.md)** | Сборка, прошивка, сеть, полётные процедуры — старт «с нуля» |
| 🗺️ **[Роадмапа](backlog/roadmap.md)** | Треки A–F, вехи M1–M4, живые статусы |
| 🏗️ [software-plan](backlog/software-plan.md) | Архитектура, модель failsafe, этапы |
| 🌐 [p2p-network](firmware/docs/p2p-network.md) | Спецификация blimpnet v0/v1 |
| 📐 [ADR](firmware/docs/adr/) | Ключевые решения (в т.ч. ADR-0005: полная наблюдаемость параметров) |
| 📝 [handoffs](firmware/docs/handoffs/) | Отчёты сессий: сделано, ловушки, точка остановки |
| 📖 [GLOSSARY](GLOSSARY.md) | Словарь проекта |

## Разработка

- Правила кода и работа агентов — [`AGENTS.md`](AGENTS.md) и [`firmware/AGENTS.md`](firmware/AGENTS.md).
- CI на каждый push/PR: хост-сборка + все C++ тесты, python-тесты (blimpnet/fleet),
  кросс-сборка прошивки.
- Принцип: **виртуальный дирижабль — та же прошивка** (сим исполняет настоящее
  ядро), поэтому тюнинг и сценарии переносятся на железо без сюрпризов.
- Архитектурная цель (ADR-0005): если параметр может быть виден — он виден;
  если изменён — есть возможность его изменить. Из любой точки цепи.

## Статус вех

| Веха | Содержание | Статус |
|---|---|---|
| **M1 — «Стенд живёт»** | Прошивка общается с миром, телеметрия, remote-flash, blimpnet по железу | 🔄 почти (FC↔ESP по UART поднят; сквозная цепь до базы) |
| **M2 — «Летает на привязи»** | Моторы, стабилизация, failsafe, полный контур | ⬜ ждёт стенд с моторами |
| **M3 — «Автономия»** | UWB-позиция, position hold, миссии | ⬜ |
| **M4 — «Флот»** | Два аппарата: роли, Model Match, сетевой мониторинг | ⬜ |

> Детальные статусы и критерии — в [roadmap](backlog/roadmap.md).
> Живая доска задач: **[The Blimp Project](https://github.com/orgs/Innopolis-Robotics-Society/projects/3)**.
