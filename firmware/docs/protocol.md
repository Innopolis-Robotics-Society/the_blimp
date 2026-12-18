# Протокол борта: MAVLink 2 (минимальный диалект)

Единый протокол борта — MAVLink 2. Решение: [adr/0003-ground-link-mavlink-wifi.md](adr/0003-ground-link-mavlink-wifi.md).

## Каналы

| Канал | Транспорт | Назначение |
|---|---|---|
| Земля ↔ борт | MAVLink 2 / Wi-Fi UDP через ESP-мост (UART FC ↔ ESP ↔ Wi-Fi) | телеметрия, команды, миссии, параметры |
| UWB → FC | ESP → FC MAVLink-сообщением (диалект / `VISION_POSITION_ESTIMATE`) | позиция метки |
| Пульт → FC | ELRS/CRSF, отдельный UART | ручное управление (не MAVLink) |

## Адресация (флот)

| Элемент | Значение |
|---|---|
| SysID борта | 1..N, уникален на аппарат (маршрутизация флота — штатная возможность MAVLink) |
| CompID автопилота | `MAV_COMP_ID_AUTOPILOT1` |
| CompID источника UWB-позиции | `MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY` |
| SysID наземной станции | 255 |

## Диалект v0 (минимальный)

Базовые сообщения `common`:

- `HEARTBEAT` — живость/режим/arm;
- `ATTITUDE` (Эйлер ZYX, рад + угловые скорости), `LOCAL_POSITION_NED` — состояние;
  (кватернион осознанно не используется — обоснование в `core/estimator/estimator.hpp`)
- `SYS_STATUS`, `BATTERY_STATUS` — здоровье/АКБ;
- `STATUSTEXT` — события;
- `COMMAND_LONG` / `COMMAND_ACK` — команды (arm, режим);
- `PARAM_*` — параметры (матрица микширования, PID);
- `MISSION_*` — заливка/выполнение миссий.

Свои сообщения (расширение диалекта):

- UWB-состояние (валидность, возраст данных, качество);
- (позже) состояние якорей/сети для дашборда.

## Правила

- Источник истины — **`dialects/blimp.xml`**; C-стек генерируется в
  `src/core/mavlink/generated/` (коммитится в git) скриптом
  `scripts/generate_mavlink.py`; сборка прошивки Python не требует.
- Кодирование/декодирование диалекта проверяется **golden-векторами**
  (`tests/test_mavlink_dialect.cpp`): вектора вычисляются pymavlink
  (`scripts/golden_vectors.py`) и обязаны совпадать с нашим C-стеком байт в байт.
- Версия диалекта — в имени XML и в `AUTOPILOT_VERSION`; изменения — только
  обратно совместимые (extensions), либо новая версия.
- Потоки телеметрии настраиваются через `REQUEST_MESSAGE`/интервалы; частоты —
  минимально достаточные (сим и железо — одинаковая логика).
