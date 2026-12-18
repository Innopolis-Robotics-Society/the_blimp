#include "test_framework.hpp"

#include "core/failsafe/failsafe.hpp"
#include "core/motors/motor_output.hpp"

using blimp::failsafe::Action;
using blimp::failsafe::Inputs;
using blimp::failsafe::Monitor;
using blimp::failsafe::Phase;
using blimp::failsafe::Role;
using blimp::failsafe::Timeouts;
using blimp::motors::MotorOutput;

namespace {

// Компактные таймауты: pan-pan после > 3 тиков тишины, посадка через > 2.
Timeouts fast_timeouts()
{
    Timeouts t;
    t.pan_pan_ticks = 3;
    t.land_ticks = 2;
    return t;
}

// Все три сигнала молчат.
Inputs all_silent()
{
    Inputs in;
    in.rc_ok = false;
    in.radio_ok = false;
    in.heartbeat_ok = false;
    return in;
}

TEST(default_timeouts_are_sane)
{
    const Timeouts t = blimp::failsafe::default_timeouts();
    CHECK(t.pan_pan_ticks > 0);
    CHECK(t.land_ticks > 0);
}

TEST(pan_pan_holds_then_lands)
{
    // Политика «удержание -> посадка»: окно наблюдения -> Hold -> Kill.
    Monitor mon(fast_timeouts());
    const Inputs dead = all_silent();
    // Окно наблюдения: тишина ещё не дольше T (3 тика).
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.phase() == Phase::Normal);
    // Тишина > 3: удержание.
    CHECK(mon.update(dead) == Action::Hold);
    CHECK(mon.phase() == Phase::Hold);
    CHECK(mon.update(dead) == Action::Hold);
    // Тишина > 3 + 2: посадка (терминальный стоп).
    CHECK(mon.update(dead) == Action::Kill);
    CHECK(mon.phase() == Phase::Land);
    CHECK(mon.update(dead) == Action::Kill);
}

TEST(pan_pan_rc_alone_blocks_timer)
{
    // Живой RC в одиночку гасит pan-pan (и не даёт «потерю RC»).
    Monitor mon(fast_timeouts());
    Inputs in = all_silent();
    in.rc_ok = true;
    for (int i = 0; i < 20; ++i) {
        CHECK(mon.update(in) == Action::None);
    }
    CHECK(mon.phase() == Phase::Normal);
    // Умер и RC — тишина всех трёх: pan-pan по общему окну.
    in.rc_ok = false;
    CHECK(mon.update(in) == Action::None);
    CHECK(mon.update(in) == Action::None);
    CHECK(mon.update(in) == Action::None);
    CHECK(mon.update(in) == Action::Hold);
}

TEST(pan_pan_radio_alone_blocks_timer)
{
    // Живой радио-статус в одиночку гасит pan-pan. STANDBY: тишина RC —
    // не failsafe (None), пан-пан не срабатывает, пока жив хоть один сигнал.
    Monitor mon(fast_timeouts());
    mon.set_role(Role::Standby);
    Inputs in = all_silent();
    in.radio_ok = true;
    for (int i = 0; i < 20; ++i) {
        CHECK(mon.update(in) == Action::None);
    }
    CHECK(mon.phase() == Phase::Normal);
    in.radio_ok = false;
    CHECK(mon.update(in) == Action::None);
    CHECK(mon.update(in) == Action::None);
    CHECK(mon.update(in) == Action::None);
    CHECK(mon.update(in) == Action::Hold);
}

TEST(pan_pan_heartbeat_alone_blocks_timer)
{
    // Живой наземный heartbeat в одиночку гасит pan-pan.
    Monitor mon(fast_timeouts());
    mon.set_role(Role::Standby);
    Inputs in = all_silent();
    in.heartbeat_ok = true;
    for (int i = 0; i < 20; ++i) {
        CHECK(mon.update(in) == Action::None);
    }
    CHECK(mon.phase() == Phase::Normal);
    in.heartbeat_ok = false;
    CHECK(mon.update(in) == Action::None);
    CHECK(mon.update(in) == Action::None);
    CHECK(mon.update(in) == Action::None);
    CHECK(mon.update(in) == Action::Hold);
}

TEST(pan_pan_timer_resets_on_each_source)
{
    // Каждый источник по одиночке сбрасывает окно тишины. STANDBY: тишина
    // RC — не failsafe, чтобы щелчки прочих источников не были «потерей RC».
    Monitor mon(fast_timeouts());
    mon.set_role(Role::Standby);
    Inputs dead = all_silent();
    // 2 тика тишины...
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    // ...щелчок радио — окно сброшено.
    Inputs blip = dead;
    blip.radio_ok = true;
    CHECK(mon.update(blip) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    // ...щелчок RC.
    blip = dead;
    blip.rc_ok = true;
    CHECK(mon.update(blip) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    // ...щелчок heartbeat.
    blip = dead;
    blip.heartbeat_ok = true;
    CHECK(mon.update(blip) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    // Ни одного щелчка дольше T — только теперь pan-pan.
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::Hold);
}

TEST(pan_pan_precedes_rc_kill_in_active)
{
    // Молчит всё — это класс «pan-pan», а не «потеря RC»: даже в ACTIVE
    // действует удержание -> посадка, а не немедленный Kill.
    Monitor mon(fast_timeouts());
    const Inputs dead = all_silent();
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::Hold);
    CHECK(mon.role() == Role::Active);
}

TEST(pan_pan_applies_in_standby_too)
{
    // Failsafe каждого аппарата независим: пан-пан действует в обеих ролях.
    Monitor mon(fast_timeouts());
    mon.set_role(Role::Standby);
    const Inputs dead = all_silent();
    for (int i = 0; i < 3; ++i) {
        CHECK(mon.update(dead) == Action::None);
    }
    CHECK(mon.update(dead) == Action::Hold);
    CHECK(mon.update(dead) == Action::Hold);
    CHECK(mon.update(dead) == Action::Kill);
    CHECK(mon.phase() == Phase::Land);
}

TEST(recovery_cancels_pan_pan)
{
    // Сигнал вернулся — политика снимается, таймеры сброшены.
    Monitor mon(fast_timeouts());
    const Inputs dead = all_silent();
    for (int i = 0; i < 4; ++i) {
        const Action a = mon.update(dead);
        CHECK(a == (i < 3 ? Action::None : Action::Hold));
    }
    CHECK(mon.phase() == Phase::Hold);
    CHECK(mon.update(Inputs{}) == Action::None);
    CHECK(mon.phase() == Phase::Normal);
    // Окно наблюдения заново: 3 тика тишины — ещё не pan-pan.
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::Hold);
}

TEST(recovery_with_dead_rc_kills)
{
    // Пан-пан снят любым сигналом: радио вернулось, RC молчит -> класс
    // «потеря RC» -> Kill (в ACTIVE).
    Monitor mon(fast_timeouts());
    const Inputs dead = all_silent();
    for (int i = 0; i < 4; ++i) {
        (void)mon.update(dead);
    }
    CHECK(mon.phase() == Phase::Hold);
    Inputs radio_only = dead;
    radio_only.radio_ok = true;
    CHECK(mon.update(radio_only) == Action::Kill);
    CHECK(mon.phase() == Phase::Normal);
}

TEST(switch_away_then_total_silence_is_pan_pan)
{
    // Пилот у соседа (не failsafe), но когда молчит всё — пан-пан: брошенный
    // аппарат удерживается, затем садится.
    Monitor mon(fast_timeouts());
    Inputs away;
    away.rc_ok = false;
    away.model_match = false;
    for (int i = 0; i < 20; ++i) {
        CHECK(mon.update(away) == Action::None);
    }
    CHECK(mon.role() == Role::Standby);
    const Inputs dead = all_silent();
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::None);
    CHECK(mon.update(dead) == Action::Hold);
    CHECK(mon.update(dead) == Action::Hold);
    CHECK(mon.update(dead) == Action::Kill);
}

TEST(pan_pan_hold_freezes_throttle_then_land_stops_motors)
{
    // Интеграция с выводом моторов: Hold — тяга заморожена, посадка (Kill) —
    // стоп; повторный арминг требует полного цикла тумблером.
    Monitor mon(fast_timeouts());
    MotorOutput mo;
    mo.update_arming(1800, Action::None);  // фронт вверх — арминг
    CHECK(mo.armed());
    const float mix[blimp::motors::kMotors] = {1.0f, 1.0f, 1.0f, 1.0f};
    mo.update(mix, Action::None, 0.01f);
    CHECK(mo.throttle(0) > 0);

    // Окно наблюдения: тяга живёт по смесителю.
    const Inputs dead = all_silent();
    for (int i = 0; i < 3; ++i) {
        mo.update(mix, mon.update(dead), 0.01f);
    }
    // Удержание: тяга не меняется.
    const uint16_t held = mo.throttle(0);
    for (int i = 0; i < 2; ++i) {
        const Action a = mon.update(dead);
        CHECK(a == Action::Hold);
        mo.update(mix, a, 0.01f);
        CHECK(mo.throttle(0) == held);
    }
    // Посадка: Kill — стоп и разарминг.
    const Action land = mon.update(dead);
    CHECK(land == Action::Kill);
    mo.update_arming(1800, land);
    mo.update(mix, land, 0.01f);
    CHECK(!mo.armed());
    CHECK(mo.throttle(0) == 0);

    // Сигналы вернулись — но латч требует цикл тумблером.
    mo.update_arming(1800, Action::None);
    CHECK(!mo.armed());
    mo.update_arming(1100, Action::None);  // вниз — снять латч
    mo.update_arming(1800, Action::None);  // вверх — арминг
    CHECK(mo.armed());
}

TEST(kill_pulses_do_not_poison_arm_latch)
{
    // Историческая ловушка (handoff-2026-12-06): периодические Kill в паузах
    // радиолинка не должны отравлять латч арминга.
    Monitor mon;
    MotorOutput mo;
    mo.update_arming(1800, Action::None);
    CHECK(mo.armed());
    mo.update_arming(1100, Action::None);  // тумблер вниз
    Inputs pulse;   // RC молчит, радио/heartbeat живы -> потеря RC = Kill
    pulse.rc_ok = false;
    for (int i = 0; i < 100; ++i) {
        // Импульс Kill в паузе радиолинка при тумблере «вниз».
        CHECK(mon.update(pulse) == Action::Kill);
        mo.update_arming(1100, Action::Kill);
        // Сигнал вернулся — латч снят положением «вниз».
        CHECK(mon.update(Inputs{}) == Action::None);
        mo.update_arming(1100, Action::None);
    }
    // Полный цикл тумблером при живом линке — арминг работает.
    mo.update_arming(1800, Action::None);
    CHECK(mo.armed());
}

}  // namespace

int main()
{
    return testfw::run_all();
}
