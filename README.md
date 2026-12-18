# Кит · MicoAir H743 V2 AIO 35A

Снимок исходников и настроек на 18 декабря 2026 года. Ветка
`archive/micoair-h743` хранит старую реализацию отдельно от разработки
на Mamba. Здесь нет выгрузки с установленной MicoAir. Имена профилей
и образов отражают историю сборок, а фактическую разводку и параметры
конкретного экземпляра нужно подтвердить отдельно.

## Из чего состоял проект

| Часть | Где искать |
|---|---|
| Приложение на ArduPilot 4.7 | [ArduMotorBlimp](ArduMotorBlimp/README.md), базовый [коммит affb6e2](https://github.com/Ephy01/ArduMotorBlimp/commit/affb6e220f44f668733f8e7ae8ad1afc75ee7fe6) из `feat/six-motor` |
| Локальное состояние | Второй коммит этой ветки добавляет изменения проверок перед запуском, выхода M5/M6 на запасные контакты, установленного профиля, [профиль SITL](ArduMotorBlimp/sitl/whale-280x80x60.parm) и семь [инструментов](ArduMotorBlimp/tools) |
| Библиотеки и симулятор | [ArduPilot 331c42a5](https://github.com/ArduPilot/ardupilot/tree/331c42a50c1f68b0065d4944e55eb688b62fe9c4), [версии подмодулей](ardupilot-overlay/submodules.txt), [основной патч](ArduMotorBlimp/patches/ardupilot-331c42a.patch) и [дополнение для SPL06](ardupilot-overlay/allow-missing-spl06.patch) |
| Настройки и отпечатки сборок | [Шесть профилей, версии Python-зависимостей и исходный манифест](ArduMotorBlimp-firmware) |

Первый коммит содержит точный снимок файлов базового приложения.
Чтобы увидеть локальные доработки, выполните `git diff HEAD^ HEAD -- ArduMotorBlimp`
на втором коммите. Сырые полётные журналы, виртуальные окружения,
медиа и исполняемые образы не включены в историю Git.

## Как восстановить исходники

Для воспроизведения нужна чистая копия ArduPilot на указанном коммите с
подмодулями. Поместите каталог `ArduMotorBlimp` в её корень. Из корня
этой копии выполните `sh ArduMotorBlimp/scripts/patch-ardupilot.sh .`.
Скрипт проверяет версию и устанавливает изменения в 28 файлах.

Последнее локальное дерево также содержало отдельное изменение
`libraries/AP_HAL_ChibiOS/hwdef/MicoAir743v2/hwdef.dat`. После основного
патча его можно воспроизвести через `git apply` с путём к
`ardupilot-overlay/allow-missing-spl06.patch`. Добавка разрешает запуск
без рабочего барометра SPL06. Она не восстанавливает измерение высоты.
Оба патча проверены на исходных версиях затронутых файлов. Результат
побайтно совпал со всеми 29 локальными файлами ArduPilot. Оригинальные
45 файлов приложения, тестов, профилей и инструментов также сверены.

## Какие настройки нельзя объединять автоматически

| Файл в `ArduMotorBlimp-firmware/` | Что в нём задано |
|---|---|
| [sixmotor-installed](ArduMotorBlimp-firmware/motorblimp-sixmotor-installed.parm) | M1–M4 вертикальные на OUT1–4 с DShot300 3D. M5/M6 продольные на OUT5/6 с реверсивным PWM. Лимит микшера 0,5. RC через UART6, таймаут 1 с |
| [horizontal-out7-8](ArduMotorBlimp-firmware/motorblimp-horizontal-out7-8.parm) | Дополнение переносит M5/M6 на OUT7/8 и переводит их на DShot300 3D. Меняются маски ESC и освобождается общий таймер |
| [direct-sticks](ArduMotorBlimp-firmware/motorblimp-direct-sticks.parm) | Обнулены регуляторы крена и тангажа, оставлен P скорости рыскания. Увеличены лимиты, ослаблены проверки перед запуском |
| [whale-manual](ArduMotorBlimp-firmware/motorblimp-whale-manual.parm), [bench-nocontrol](ArduMotorBlimp-firmware/motorblimp-bench-nocontrol.parm), [tank-turn](ArduMotorBlimp-firmware/motorblimp-tank-turn.parm) | Специализированные настройки для отдельных опытов. Порядок их применения к реальному борту неизвестен |

## Что известно о бинарных образах

Все 13 файлов из [SHA256SUMS](ArduMotorBlimp-firmware/SHA256SUMS) прошли
проверку в исходном каталоге, включая три пары APJ и HEX с загрузчиком.
В Git сохранены хеши этих образов. Последний найденный результат сборки
`build-micoairv2/MicoAir743v2/bin/ardumotorblimp.apj` совпал с
`ardumotorblimp-MicoAir743v2-out78-nobaro-20261006.apj`.
Совпадение не доказывает, что именно этот файл загружали в борт.

**Не использовать комплект `firmware-rollback-5fb4081.zip` как шестимоторный.**
В той ревизии определены четыре мотора, рядом лежат шестимоторные параметры.
Контрольная сумма расширенного файла параметров также расходится с манифестом
внутри ZIP. Этот архив хранится отдельно.
