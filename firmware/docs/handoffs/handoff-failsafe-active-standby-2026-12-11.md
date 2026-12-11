# Handoff: failsafe-политика ACTIVE/STANDBY, pan-pan таймеры (A7, issue #11)

Дата: 2026-12-11. Задача: зафиксированная модель failsafe — роли ACTIVE/STANDBY,
pan-pan таймеры, действия Kill/Hold (issue #11, ветка `task/11-failsafe-active-standby`).

## Что сделано

Работа — в рабочем дереве, НЕ закоммичена (git-операции — за координатором).

### Модель (`firmware/src/core/failsafe/`)

Расширен API монитора безопасности (обратно совместимо: прежние вызовы
`Inputs{rc_ok, uwb_ok, battery_ok}` и `update()` из `src/main.cpp` и
`src/core/motors/` работают без правок):

- **Роли**: `Role::Active` / `Role::Standby`; роль назначает земля
  (`set_role`), локальный признак без земли — `radio_ok && !model_match`
  (Model Match mismatch при живом радиолинке) → STANDBY. Эффективная роль —
  `role()`.
- **Pan-pan таймеры**: по одному счётчику тишины на каждый источник сигнала
  (RC, радио-статус, наземный heartbeat) — «таймеры» детерминированные, в
  тиках суперцикла (один тик = один `update()`), не wall-clock. Pan-pan =
  молчат ВСЕ три дольше `T.pan_pan_ticks` (> T, строго).
- **Политика (таблица — в комментарии `failsafe.hpp`), первое совпадение:**
  1. Молчит всё > T пан-пан → **Hold** (этап «удержание», `Phase::Hold`);
  2. …ещё > T посадки → **Kill** (этап «посадка», `Phase::Land`);
  3. RC потерян, но связь жива (радио и/или heartbeat идут): ACTIVE → **Kill**
     («потеря RC = Kill», немедленно), STANDBY → не failsafe (None, ждём);
  4. Потеряна UWB / низкая батарея → **Hold** (как раньше, немедленно);
  5. Иначе → **None**.
- **Ключевая развязка противоречия** (см. «Ловушки», п.1): pan-pan (молчит
  всё) — это НЕ класс «потеря RC», а отдельный класс отказа; он действует в
  обеих ролях и имеет приоритет над RC-Kill. «Потеря RC = Kill» действует,
  когда RC молчит при живой инфраструктуре связи.
- `Timeouts` (тики): `pan_pan_ticks`, `land_ticks`; дефолт — из
  `blimp_config.h` (`BLIMP_RC_TIMEOUT_MS` → тики по `BLIMP_LOOP_HZ`, номинальный
  T модели = 15 с); переопределяются `set_timeouts` / конструктором.
- Фаза политики `Phase::Normal/Hold/Land` — наблюдаемость + задел для
  control-слоя (посадочный режим).

### Тесты (`firmware/tests/`)

- `test_failsafe.cpp` — базовые сценарии (3 существующих сохранены БЕЗ изменений,
  смысл не переписан): kill_wins_over_hold, standby_rc_loss_is_not_failsafe,
  ground_role_switch_is_not_latched, switch_away_by_model_match_is_not_failsafe,
  switch_away_back_to_active_then_rc_loss_kills,
  switch_away_needs_live_radio, standby_keeps_independent_failsafes.
- `test_failsafe_policy.cpp` (новый) — pan-pan таймеры/фазы + интеграция:
  pan_pan_holds_then_lands; pan_pan_{rc,radio,heartbeat}_alone_blocks_timer;
  pan_pan_timer_resets_on_each_source; pan_pan_precedes_rc_kill_in_active;
  pan_pan_applies_in_standby_too; recovery_cancels_pan_pan;
  recovery_with_dead_rc_kills; switch_away_then_total_silence_is_pan_pan;
  pan_pan_hold_freezes_throttle_then_land_stops_motors (MotorOutput: Hold —
  тяга заморожена, Land→Kill — стоп, повторный арминг — цикл тумблером);
  kill_pulses_do_not_poison_arm_latch (историческая ловушка handoff-2026-12-06:
  периодические Kill не отравляют латч арминга).
- `tests/CMakeLists.txt` — одна строка: `add_blimp_test(test_failsafe_policy)`.

### Файлы

- `firmware/src/core/failsafe/failsafe.hpp` (расширенный API + документация модели)
- `firmware/src/core/failsafe/failsafe.cpp` (реализация)
- `firmware/tests/test_failsafe.cpp` (расширен)
- `firmware/tests/test_failsafe_policy.cpp` (новый)
- `firmware/tests/CMakeLists.txt` (+1 строка регистрации)

Ничего больше не тронуто: `src/main.cpp`, `src/core/motors/`, `sim/`, доки-планы
не менялись (API обратно совместим — минимальные правки вызывающего кода не
потребовались).

### Прогоны (все зелёные)

- Хост: `cd firmware && cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure`
  → **19/19 Passed** (18 прежних + test_failsafe_policy), warnings отсутствуют.
- Кросс: `cmake -B build-fw -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-arm-none-eabi.cmake
  -DSTM32CUBE_F7_DIR=…/the_blimp/firmware/third_party/STM32CubeF7 && cmake --build build-fw`
  → `blimp_fc.elf/.bin/.hex` собраны; warnings — только предупреждения newlib о
  стабах `_close/_read/_write/_lseek` (артефакт тулчейна, были и до правок);
  наш код чистый. HAL в этом worktree не скачан — использован каталог из
  главного чекаута (только чтение); для CI/своего дерева: `./scripts/fetch_hal.sh`.

## Точка остановки

Задача A7 по критериям §2 CONTEXT.md выполнена: модель в `src/core/failsafe/`
(роли, pan-pan таймеры, Kill/Hold по таблице), сценарии покрыты тестами, тесты
зелёные, сборка без warnings (хост + кросс). Осталось только отложенное (см.
ниже) и коммит координатором.

## Ловушки

1. **Развязка противоречия «потеря RC = всегда Kill» vs «Hold в pan-pan»**
   (главное interpretive-решение задачи): в §3.6 плана обе строки применимы
   одновременно, когда молчит всё (pan-pan включает потерю RC). Принято:
   pan-pan — отдельный класс отказа («молчит всё») с политикой
   «удержание → посадка» в ОБЕИХ ролях и приоритетом над RC-Kill; RC-Kill
   действует, когда RC молчит при живой связи (радио-статус и/или heartbeat).
   Иначе политика pan-pan была бы недостижима для ACTIVE (а строка «ACTIVE и
   потеря RC > T» намеренно квалифицирована ролью, а pan-pan — нет).
   **Если координатор трактует иначе** — меняется одно место в
   `failsafe::Monitor::update` (блок `if (!any_signal)`) и тест
   `pan_pan_precedes_rc_kill_in_active`.
2. **Этап «посадка» отображён в `Action::Kill`** (терминальный стоп моторов):
   в модели действий только Kill/Hold, отдельного Land нет; управляемое
   снижение — будущий режим control-слоя (фаза `Phase::Land` уже отдаётся
   наружу). Уточнить на этапе посадочных режимов (B-трек).
3. **Латч арминга** (handoff-2026-12-06, «arming latch poisoned by repeated
   failsafe Kills») — не отравляется повторными Kill (решено в
   `MotorOutput::update_arming` ещё раньше; здесь закреплено сценариями
   `kill_pulses_do_not_poison_arm_latch` и
   `pan_pan_hold_freezes_throttle_then_land_stops_motors`).
4. **`Inputs::rc_ok` = «RC-свежесть уже > T»** (таймаут дебаунса RC —
   `BLIMP_RC_TIMEOUT_MS`, считается вызывающей стороной из-за ELRS
   «on-change» трафика): поэтому потеря RC → Kill немедленна внутри модели,
   а pan-pan-таймеры (тики) — собственные таймеры монитора. Не путать уровни.
5. **`switch_away_needs_live_radio`**: локальный признак switch-away требует
   живого RADIO_STATUS/link-stats от RX при Model Match mismatch — это
   ровно то, что «проверить на стенде» в §3.6 плана. Без живого радио
   консервативно считаем потерей RC (Kill).
6. **Новые поля `Inputs` добавлены В КОНЕЦ** (`radio_ok`, `heartbeat_ok`,
   `model_match`) — прежняя агрегатная инициализация в `main.cpp` остаётся
   валидной; дефолты `true` сохраняют текущее поведение прошивки на стенде
   байт-в-байт (пан-пан/switch-away не активны, пока вызывающая сторона их
   не запитает).
7. Таймеры — тики суперцикла (`update()` = 1 тик), детерминировано; счётчики
   насыщаются (без переполнения); сумма таймаутов защищена от overflow.

## Следующие шаги

1. **Интеграция в `src/main.cpp`** (намеренно НЕ делал — вне области §4
   CONTEXT.md, API совместимо): запитать `radio_ok` от свежести RADIO_STATUS
   (в `link.parse` есть `Event::RadioStatus`), `heartbeat_ok` от наземного
   HEARTBEAT (сейчас входящий HEARTBEAT вообще не парсится — нужен
   `core/mavlink/link`), `model_match` — по признаку «каналы наши» (проверить
   на стенде, шлёт ли RX RADIO_STATUS при mismatch). После этого pan-pan и
   switch-away оживут на железе.
2. **Ручки таймаутов в `blimp_config.h`** (`BLIMP_PANPAN_TIMEOUT_MS` и т.п.) —
   сейчас дефолт привязан к `BLIMP_RC_TIMEOUT_MS`; файл вне области задачи,
   не трогал.
3. **Отложено (по критериям задачи):**
   - «сценарии в симе» уровня SITL — задача **B4** (wave 2) поверх этой модели;
     `sim/sitl` НЕ трогал (параллельная задача);
   - «проверка на стенде» — делает **человек на железе** (плюс открытый вопрос
     §3.6 плана: продолжает ли RX слать link-stats/RADIO_STATUS при mismatch).
4. Кандидат на уточнение модели: длительность этапа «удержание» до «посадки»
   (сейчас = номинальному T = 15 с) — тюнить в sim-сценариях B4.
