// Регрессионные сценарии failsafe в цикле сима (B4, issue #18).
//
// Модель failsafe — зафиксированная (GLOSSARY.md, backlog/software-plan.md
// §3.6, src/core/failsafe/failsafe.hpp); здесь она проверяется «в цикле»:
// сценарный контур sim/scenarios/scenario_loop (настоящее ядро: control/
// mixer/MotorOutput/failsafe вокруг физики) + инъекция отказов в сигналы
// монитора:
//
//   1. потеря RC = Kill (НЕ Hold!) немедленно, инфраструктура связи жива;
//   2. pan-pan (молчат RC + радио-статус + heartbeat) = Hold -> Land (Kill);
//   3. switch-away (пульт у соседа) = STANDBY, НЕ failsafe — режим
//      продолжается.
//
// Детерминизм: фиксированный dt (100 Гц), без RNG и wall-clock; таймауты
// монитора — в тиках сим-цикла (компактные, чтобы сценарии были недолгими).
// Физика и сценарный контур компилируются в этот translation unit напрямую
// (образец — tests/test_sitl_manual.cpp): в tests/CMakeLists.txt допустима
// лишь одна строка регистрации теста.

#include "../sim/physics/physics.hpp"
#include "../sim/physics/physics.cpp"
#include "../sim/scenarios/scenario_loop.hpp"
#include "../sim/scenarios/scenario_loop.cpp"

#include "test_framework.hpp"

using blimp::failsafe::Action;
using blimp::failsafe::Phase;
using blimp::failsafe::Role;
using blimp::failsafe::Timeouts;
using blimp::sim::Physics;
using blimp::sim::scenario::channels_from_sticks;
using blimp::sim::scenario::ScenarioInput;
using blimp::sim::scenario::Vehicle;

namespace {

constexpr double kDt = 0.01;  // фиксированный шаг, 100 Гц

// Переключатель арминга, мкс (пороги — core/motors/motor_output.hpp).
constexpr uint16_t kArmSwitchHighUs = 1800;
constexpr uint16_t kArmSwitchLowUs = 1000;

// Компактные таймауты пан-пан (в тиках сим-цикла): окно наблюдения 2 с,
// этап «удержание» 2 с, этап «посадка» 1 с при dt = 0.01.
Timeouts fast_timeouts()
{
    Timeouts t;
    t.pan_pan_ticks = 200;
    t.land_ticks = 100;
    return t;
}

// Номинальные входы: все сигналы живы, ручной режим, стик газа `forward`.
ScenarioInput nominal_input(float forward)
{
    ScenarioInput in;
    in.rc = channels_from_sticks(0.0f, 0.0f, forward, 0.0f, kArmSwitchHighUs);
    return in;
}

void run_steps(Vehicle &veh, const ScenarioInput &in, int steps)
{
    for (int i = 0; i < steps; ++i) {
        veh.step(in, kDt);
    }
}

}  // namespace

// 1. Потеря RC при живой инфраструктуре связи (радио-статус + наземный
//    heartbeat продолжают идти) — это НЕ pan-pan, а «потеря RC»: Kill
//    немедленно, в тот же тик. Модель зафиксирована: Kill, НЕ Hold.
TEST(rc_loss_is_immediate_kill_not_hold)
{
    Physics physics;  // покой, без ветра
    Vehicle veh(physics, fast_timeouts());

    ScenarioInput in = nominal_input(0.5f);
    run_steps(veh, in, 300);  // 3 с разгона
    CHECK(veh.armed());
    CHECK(veh.last_action() == Action::None);
    CHECK(veh.state().vx_mps > 0.3);

    // Потеря RC: каналы молчат, инфраструктура связи жива.
    in.rc_ok = false;
    veh.step(in, kDt);
    CHECK(veh.last_action() == Action::Kill);   // немедленно, тот же тик
    CHECK(veh.last_action() != Action::Hold);   // зафиксированная модель!
    CHECK(!veh.armed());
    for (size_t i = 0; i < blimp::motors::kMotors; ++i) {
        CHECK(veh.throttle(i) == 0);            // стоп моторов
    }
    CHECK(veh.phase() == Phase::Normal);        // класс отказа — не пан-пан

    // Kill держится, пока RC молчит; тяги нет — скорость гасится
    // сопротивлением (разгон прекращён).
    const double vx_before = veh.state().vx_mps;
    run_steps(veh, in, 200);
    CHECK(veh.last_action() == Action::Kill);
    CHECK(!veh.armed());
    CHECK(veh.state().vx_mps < vx_before);

    // Возврат RC: латч Kill требует полного цикла переключателем —
    // при «всё ещё поднятом» переключателе арминг заблокирован.
    in.rc_ok = true;
    run_steps(veh, in, 10);
    CHECK(!veh.armed());
    in.rc = channels_from_sticks(0.0f, 0.0f, 0.5f, 0.0f, kArmSwitchLowUs);
    run_steps(veh, in, 10);
    CHECK(!veh.armed());
    in.rc = channels_from_sticks(0.0f, 0.0f, 0.5f, 0.0f, kArmSwitchHighUs);
    run_steps(veh, in, 10);
    CHECK(veh.armed());
}

// 2. Pan-pan: молчат ВСЕ три сигнала (RC + радио-статус + наземный
//    heartbeat) — политика «удержание -> посадка»: окно наблюдения ->
//    Hold (тяга заморожена, режим продолжается) -> Land (терминальный Kill).
TEST(pan_pan_holds_then_lands_in_sim_loop)
{
    Physics physics;
    Vehicle veh(physics, fast_timeouts());

    ScenarioInput in = nominal_input(0.6f);
    run_steps(veh, in, 200);  // 2 с разгона
    CHECK(veh.armed());
    CHECK(veh.state().vx_mps > 0.3);

    // Pan-pan: тишина всех трёх источников.
    in.rc_ok = false;
    in.radio_ok = false;
    in.heartbeat_ok = false;

    // Окно наблюдения: тишина <= 200 тиков (2 с) — ещё не пан-пан.
    for (int i = 0; i < 200; ++i) {
        veh.step(in, kDt);
        CHECK(veh.last_action() == Action::None);
    }

    // Тишина > 200 тиков: этап «удержание» — тяга заморожена на последнем
    // значении, режим продолжается.
    veh.step(in, kDt);
    CHECK(veh.last_action() == Action::Hold);
    CHECK(veh.phase() == Phase::Hold);
    CHECK(veh.armed());
    const uint16_t held[blimp::motors::kMotors] = {
        veh.throttle(0), veh.throttle(1), veh.throttle(2), veh.throttle(3)};
    CHECK(held[0] > blimp::motors::kThrottleMin);
    const double x_at_hold = veh.state().x_m;
    for (int i = 0; i < 99; ++i) {
        veh.step(in, kDt);
        CHECK(veh.last_action() == Action::Hold);
        for (size_t m = 0; m < blimp::motors::kMotors; ++m) {
            CHECK(veh.throttle(m) == held[m]);  // тяга не меняется
        }
    }
    CHECK(veh.state().x_m > x_at_hold);  // тяга держится — продолжаем движение

    // Тишина > 200 + 100 тиков: этап «посадка» — терминальный стоп (Kill).
    veh.step(in, kDt);
    CHECK(veh.last_action() == Action::Kill);
    CHECK(veh.phase() == Phase::Land);
    CHECK(!veh.armed());
    for (size_t m = 0; m < blimp::motors::kMotors; ++m) {
        CHECK(veh.throttle(m) == 0);
    }
    run_steps(veh, in, 50);
    CHECK(veh.last_action() == Action::Kill);
}

// 3. Switch-away: пилот переключился на соседний аппарат — радиолинк
//    пульта жив, но каналы не наши (Model Match mismatch). Это НЕ failsafe:
//    роль STANDBY, текущий режим продолжается. Контраст: те же «замороженные»
//    каналы, но каналы снова «наши» — это потеря RC = Kill.
TEST(switch_away_is_standby_not_failsafe)
{
    Physics physics;
    Vehicle veh(physics, fast_timeouts());

    ScenarioInput in = nominal_input(0.5f);
    run_steps(veh, in, 300);
    CHECK(veh.armed());
    const double x_at_switch = veh.state().x_m;

    // Пульт у соседа: radio жив, каналы не наши, «наши» каналы молчат.
    // Каналы «заморожены» на последних значениях — режим продолжается.
    in.rc_ok = false;
    in.model_match = false;
    for (int i = 0; i < 500; ++i) {
        veh.step(in, kDt);
        CHECK(veh.last_action() == Action::None);  // НЕ failsafe
    }
    CHECK(veh.role() == Role::Standby);
    CHECK(veh.armed());
    CHECK(veh.throttle(0) > blimp::motors::kThrottleMin);  // тяга не сброшена
    CHECK(veh.state().x_m - x_at_switch > 3.0);            // режим продолжается

    // Контраст той же тишины RC: каналы снова «наши» (Model Match) —
    // потеря RC = Kill немедленно.
    in.model_match = true;
    veh.step(in, kDt);
    CHECK(veh.last_action() == Action::Kill);
}

// 4. Роль STANDBY, назначенная землёй: тишина RC — не failsafe; пан-пан
//    действует в ОБЕИХ ролях (удержание -> посадка).
TEST(standby_role_and_pan_pan_in_standby)
{
    Physics physics;
    Vehicle veh(physics, fast_timeouts());
    veh.set_role(Role::Standby);  // роль назначает земля (дашборд)

    ScenarioInput in = nominal_input(0.5f);
    run_steps(veh, in, 200);

    // Тишина RC при живой инфраструктуре — не failsafe (пульт у другого).
    in.rc_ok = false;
    run_steps(veh, in, 300);
    CHECK(veh.last_action() == Action::None);
    CHECK(veh.role() == Role::Standby);

    // Pan-pan в STANDBY: молчат все три -> Hold -> Land (Kill).
    in.radio_ok = false;
    in.heartbeat_ok = false;
    for (int i = 0; i < 200; ++i) {
        veh.step(in, kDt);
        CHECK(veh.last_action() == Action::None);
    }
    for (int i = 0; i < 100; ++i) {
        veh.step(in, kDt);
        CHECK(veh.last_action() == Action::Hold);
    }
    veh.step(in, kDt);
    CHECK(veh.last_action() == Action::Kill);
    CHECK(veh.phase() == Phase::Land);
}

int main()
{
    return testfw::run_all();
}
