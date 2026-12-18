# Handoff: проект «Автономный дирижабль» — состояние на 2026-12-03

Краткий контекст для нового агента. Детали — в указанных артефактах, здесь только
то, чего нет в документах, и точка, на которой мы остановились.

---

## 1. Что это за проект

Флот дирижаблей в помещении: своя прошивка FC с нуля (C++20 + STM32 HAL +
суперцикл), симулятор, сеть ESP-узлов (P2P-протокол blimpnet), дашборд флота.
Дизайн-документы (читать ПЕРВЫМИ, не дублирую):

- `the_blimp/backlog/roadmap.md` — роадмапа, треки A–F, вехи M1–M4.
- `the_blimp/backlog/software-plan.md` — архитектура, топология связи (§2.1–2.2), модель failsafe.
- `the_blimp/firmware/AGENTS.md` — правила работы в репозитории (обязательно!).
- Исследования: `the_blimp/backlog/research-*.md` (6 отчётов), `edgetx-cli-fix.md`, `edgetx-telem-input.md`, `firmware-observability.md`, `research-boot-stm32f722.md`, `research-hardware-mamba.md`.

**Легаси-ловушка:** в рабочей области есть старые репозитории прошлых итераций
(`the_blimp_swp`, `the_blimp_capstone`, `/home/daniyar/blimp-workspace/legacy/ardupilot`, и др.) — их
НЕ использовать, список в `the_blimp/firmware/AGENTS.md`.

---

## 2. ГЛАВНОЕ: где мы застряли (отладка старта прошивки FC)

**Плата:** Mamba F722 APP MK4, таргет `MAMBAF722_2022B`, MCU STM32F722RET6.
Светодиоды на плате **работают** (проверено Betaflight: LED0 = PC15).
UART1 (PB6/PB7) — ELRS-приёмник (это подтверждено конфигом Betaflight с живой платы).

**Симптом:** наша прошивка (`build-fw/blimp_fc.bin`) прошивается (flash.sh с
верификацией чтением — байт в байт), плата стартует (не остаётся в DFU), но:
LED не мигает (тёмный), USB CDC «Blimp FC» не перечисляется, телеметрия на пульте
отсутствует. Betaflight на той же плате — работает (LED мигает).

**Уже найдено и исправлено (не искать заново):**
1. `tools/flash.sh` не делал `:leave` (нулевой DNLOAD) — приложение вообще не
   стартовало после прошивки. Исправлено; добавлена опция `--stay` (прошить без
   запуска).
2. «Грязный» старт после DfuSe `:leave` (Go-команда AN2606): загрузчик оставляет
   PLL источником SYSCLK; `HAL_RCC_OscConfig` отказывается перенастраивать PLL →
   падение в Error_Handler до USB. Агент починил (переключение на HSI перед
   перенастройкой) — см. отчёт `firmware-observability.md`.
3. Телеметрия уходила на пины моторов (PA9/PA10) вместо UART1 — исправлено на PB6/PB7.

**Текущие гипотезы (в порядке проверяемости):**
- **H1: сломана загрузка с флеша (option bytes BOOT_ADDx).** RM0431 §1.9:
  BOOT0=0 → адрес из BOOT_ADD0 (заводское: флеш). Если BOOT_ADD0 переписан —
  чистый сброс грузит «в никуда» (тишина без DFU — ровно наш симптом!).
  Betaflight при этом мог работать, потому что конфигуратор запускает его через
  Go (мимо BOOT_ADDx). Лечение: STM32CubeProgrammer, сброс option bytes.
- **H2: наш старт падает до конструкторов** (SystemInit/копирование .data) —
  но символы линковки проверены и корректны.
- **H3 (для blinky):** кастомный векторник `src/diag/startup_min.s` заполнен
  нулями — при «грязном» Go-старте с включёнными прерываниями прыжок в адрес 0.

**ПОСЛЕДНИЙ ЗАПРОШЕННЫЙ ТЕСТ (не выполнен!):**
1. Пользователь прошивает Betaflight (через свой Betaflight Configurator — он это умеет);
2. **Переподключает USB БЕЗ нажатия кнопок** (чистый сброс);
3. Вердикт: Betaflight стартует → H2 (наша проблема); не стартует → H1 (option bytes).

Если H1: читать/править option bytes (BOOT_ADD0/1 по умолчанию 0x00200000 /
0x00400000) через STM32CubeProgrammer. Если H2: бинарный поиск по этапам старта.

**Диагностика на плате:** язык светодиода в нашей прошивке — `led_blink` по
стадиям (конструктор → init → clock → pins → drivers), heartbeat 1 Гц в главном
цикле; диагностическая прошивка `blimp_blinky.bin` (`src/diag/`) — веер пинов
PC15/PC14/PC13/PB2/PB3/PA15 квадратной волной 1 Гц.

---

## 3. Окружение и железо (неочевидное)

- **WSL2 + usbipd** (Windows): `usbipd.exe attach --wsl --busid X-Y` после КАЖДОГО
  переподключения/ребута; новые устройства требуют `usbipd bind` от администратора
  Windows. DTR/break через usbipd не проходят. «Зомби»-порты `/dev/ttyACM*` после
  отвалов usbipd вешают открывшего их процесс в D-state (неубиваемо!) — открывать
  порты только с таймаутом/в подпроцессах, проверять живость.
- **dfu-util** работает только от root: используется `wsl.exe -u root -e dfu-util ...`
  (без пароля). Установлен в `/home/daniyar/blimp-workspace/dfu-util/extracted/usr/bin/dfu-util`.
- **Пульт** RadioMaster TX12 MK2: кастомный EdgeTX (два наших патча: CLI-фикс +
  телеметрийный ввод по VCP; бинари в `/home/daniyar/blimp-workspace/edgetx-build/`). CLI пульта
  доступен по USB (`tools/radio.py`) — там есть `serialpassthrough rfmod 0` (мост
  к внутреннему ELRS-модулю, бод **3.75M**!) и `set rfmod N power/bootpin`.
- **ELRS-стек**: всё на 4.1.0 (TX-модуль, EP1/EP2), регдомен ISM 2400, режим
  **MAVLink-RC** (Link Mode=MAVLink; FC↔RX UART 460800; RC приходит как
  RC_CHANNELS_OVERRIDE). Binding phrase — в `tools/logs/elrs-bindphrase.txt`
  (в git не коммитится; значение здесь НЕ привожу). ESP-NOW-секрет сети — в
  `tools/logs/espnow-secret.txt` (тоже не в git).
- Телеметрия на пульте в режиме Telem Mirror отдаётся в CRSF-конвертации (кадры
  0x08 Battery, 0x21 FlightMode, 0x14 LinkStatistics) — удобный канал наблюдения
  за FC без USB.

---

## 4. Что сделано (сводно; детали — в roadmap/коммитах)

- Ядро прошивки + MAVLink-диалект + `mavlink/link` (RC in, телеметрия out) —
  **15/15 C++-сьютов**, golden-тесты MAVLink сверены с pymavlink.
- blimpnet (P2P-протокол: flood+TTL multi-hop, ACK, фрагментация) — C++ + Python,
  golden-векторы, `test_net_mesh`.
- `tools/fleet` — управление сетью ESP-точек (discover/flash/provision/monitor/
  ota/link-test), 242 python-теста, веб-интерфейс (`tools/fleet/web/`).
- Симулятор: физика этапа А + property-тесты, `blimp_sim` шлёт MAVLink по UDP.
- Инструменты стенда: `tools/flash.sh` (auto-DFU через Betaflight `bl`, верификация
  чтением, `--stay`), `bench.py`, `radio.py`, `elrs_mod.py`, `attach_usb.sh`.
- Субагенты: рабочий паттерн — `setsid nohup pi -p "$(cat prompt.md)" > log &`,
  cwd = репозиторий; агенты НЕ делают git-операций (правило AGENTS.md), координатор
  проверяет тесты и коммитит. Отчёты — в `the_blimp/backlog/`.

## 5. Ближайшие шаги (контекст следующей сессии)

1. Закрыть отладку старта FC (тест с Betaflight → H1/H2 → лечение).
2. Дождаться/обработать research-агента по разводке платы (шелкография LED/UART).
3. После старта FC: телеметрия на пульте (Battery/FlightMode) → milestone M1
   (roadmap) → интеграционный прогон: `fleet discover` → blimpnet FC→ESP→PC.
4. Параллельно: симулятор (B1/B2 из roadmap).

## 6. Suggested skills

- **diagnosing-bugs** — для закрытия отладки старта FC (это текущая задача).
- **research** — если понадобятся ещё данные из документации ST/Diatone.
- **tdd** — при развитии ядра/симулятора (в проекте уже golden-тесты и property-тесты).
- **writing-for-agents** — при правках AGENTS.md/инструкций для субагентов.
- **code-review** — при ревью сдач субагентов перед вливанием.

---
Секреты (binding phrase, ESP-NOW) не включены в документ — смотри файлы в
`tools/logs/` (gitignored).
