// Регрессионные сценарии position hold и «миссии из точек» в цикле сима
// (B4, issue #18).
//
// Сценарный контур sim/scenarios/scenario_loop исполняет настоящее ядро
// (control position hold -> mixer -> MotorOutput -> физика 6-DOF) с
// инъекцией задания. Возмущения: постоянный встречный ветер (sim/physics),
// импульсы скорости, порывы ветра (ГСЧ с seed — детерминированно).
//
// ДОПУЩЕНИЕ (зафиксировано в handoff): «миссия» = последовательность
// путепoint-ов со сменой setpoint'ов position hold при достижении точки
// (sim/scenarios/waypoint_mission.hpp). Полный MISSION-протокол из браузера —
// задача D3/#28, здесь не делается.
//
// Управляемость (см. handoff): геометрия моторов sim/physics даёт тягу в
// плоскости корпуса + момент рыскания — управляемы ось x (при удержанном
// курсе) и курс; по y/z управляющего воздействия нет, поэтому сценарии
// планарные (x + курс), возмущения — по управляемой оси. Возврат «назад» по
// x обеспечивается встречным ветром (тяга односторонняя — торможение
// сопротивлением/ветром).
//
// Детерминизм: фиксированный dt (100 Гц), seed порывов; сценарий 3 проверяет
// побитовую воспроизводимость.

#include "../sim/physics/physics.hpp"
#include "../sim/physics/physics.cpp"
#include "../sim/scenarios/scenario_loop.hpp"
#include "../sim/scenarios/scenario_loop.cpp"
#include "../sim/scenarios/waypoint_mission.hpp"

#include "test_framework.hpp"

#include <cstddef>

using blimp::sim::Params;
using blimp::sim::Physics;
using blimp::sim::PhysicsState;
using blimp::sim::scenario::channels_from_sticks;
using blimp::sim::scenario::ScenarioInput;
using blimp::sim::scenario::Vehicle;
using blimp::sim::scenario::Waypoint;
using blimp::sim::scenario::WaypointMission;

namespace {

constexpr double kDt = 0.01;  // фиксированный шаг, 100 Гц

// Встречный ветер по управляемой оси x (постоянный, без порывов):
// возмущение удержания + «тормоз» для возврата к setpoint.
Params headwind_params(double wind_x_mps)
{
    Params p;
    p.wind_x_mps = wind_x_mps;
    return p;
}

// Переключатель арминга, мкс (пороги — core/motors/motor_output.hpp).
constexpr uint16_t kArmSwitchHighUs = 1800;

// Входы «взведены»: переключатель арминга поднят, стики в центре.
ScenarioInput armed_input()
{
    ScenarioInput in;
    in.rc = channels_from_sticks(0.0f, 0.0f, 0.0f, 0.0f, kArmSwitchHighUs);
    return in;
}

// Position hold: target_x — цель по x, остальные оси — ноль.
ScenarioInput hold_input(float target_x)
{
    ScenarioInput in = armed_input();
    in.position_hold = true;
    in.target_m[0] = target_x;
    return in;
}

void run_steps(Vehicle &veh, const ScenarioInput &in, int steps)
{
    for (int i = 0; i < steps; ++i) {
        veh.step(in, kDt);
    }
}

// Побитовое равенство состояний физики (поля double, точное ==).
bool states_equal(const PhysicsState &a, const PhysicsState &b)
{
    return a.x_m == b.x_m && a.y_m == b.y_m && a.z_m == b.z_m &&
           a.yaw_rad == b.yaw_rad && a.vx_mps == b.vx_mps &&
           a.vy_mps == b.vy_mps && a.vz_mps == b.vz_mps &&
           a.yaw_rate_rps == b.yaw_rate_rps && a.roll_rad == b.roll_rad &&
           a.pitch_rad == b.pitch_rad && a.qw == b.qw && a.qx == b.qx &&
           a.qy == b.qy && a.qz == b.qz &&
           a.roll_rate_rps == b.roll_rate_rps &&
           a.pitch_rate_rps == b.pitch_rate_rps;
}

// Скрипт детерминизма (сценарий 3): удержание под порывами ветра, импульсы,
// смена цели (миссия), провал UWB (Hold) и восстановление. Снимки состояния —
// на границах фаз.
struct ScriptSnapshots {
    PhysicsState snap[5];
};

void run_scripted(Physics &physics, Vehicle &veh, ScriptSnapshots &out)
{
    ScenarioInput in = hold_input(2.0f);
    run_steps(veh, in, 3000);                       // удержание под порывами
    out.snap[0] = veh.state();

    PhysicsState s = veh.state();
    s.vx_mps += 0.8;
    physics.set_state(s);                           // импульс «перелёт»
    run_steps(veh, in, 2000);
    out.snap[1] = veh.state();

    in = hold_input(0.5f);                          // смена цели (миссия)
    run_steps(veh, in, 3000);
    out.snap[2] = veh.state();

    in.uwb_ok = false;                              // потеря UWB -> Hold
    run_steps(veh, in, 300);
    out.snap[3] = veh.state();

    in.uwb_ok = true;                               // восстановление
    run_steps(veh, in, 2000);
    out.snap[4] = veh.state();
}

}  // namespace

// 1. Position hold при встречном ветре: сходимся к setpoint и замираем;
//    импульсы скорости в обе стороны — возврат к setpoint; курс/боковой
//    дрейф не «уезжают» (планарная динамика).
TEST(position_hold_returns_to_setpoint_after_disturbance)
{
    Physics physics(headwind_params(-0.25));
    Vehicle veh(physics);

    ScenarioInput in = hold_input(2.0f);
    run_steps(veh, in, 5000);  // 50 с удержания при ветре
    CHECK(veh.armed());
    CHECK_NEAR(veh.state().x_m, 2.0, 0.35);
    CHECK_NEAR(veh.state().vx_mps, 0.0, 0.15);
    CHECK_NEAR(veh.state().yaw_rad, 0.0, 1e-9);  // курс удержан
    CHECK_NEAR(veh.state().y_m, 0.0, 1e-9);      // планарная динамика
    CHECK_NEAR(veh.state().z_m, 0.0, 1e-9);

    // Импульс скорости вперёд («перелёт» через цель) — возврат.
    PhysicsState s = veh.state();
    s.vx_mps += 0.8;
    physics.set_state(s);
    run_steps(veh, in, 2500);  // 25 с
    CHECK_NEAR(veh.state().x_m, 2.0, 0.35);
    CHECK_NEAR(veh.state().vx_mps, 0.0, 0.15);

    // Импульс скорости назад («снос» ветром) — возврат.
    s = veh.state();
    s.vx_mps -= 0.6;
    physics.set_state(s);
    run_steps(veh, in, 2500);
    CHECK_NEAR(veh.state().x_m, 2.0, 0.35);
    CHECK_NEAR(veh.state().vx_mps, 0.0, 0.15);
    CHECK_NEAR(veh.state().yaw_rad, 0.0, 1e-9);
}

// 2. «Миссия из точек»: последовательность путепoint-ов (смена setpoint'ов
//    position hold при достижении точки) проходится по порядку, аппарат
//    заканчивает у последней точки. Полный MISSION-протокол — D3/#28.
TEST(mission_follows_waypoints_in_order)
{
    Physics physics(headwind_params(-0.3));  // ветер — «тормоз» для возврата
    Vehicle veh(physics);

    WaypointMission mission;
    CHECK(mission.add({2.0f, 0.0f, 0.0f}));
    CHECK(mission.add({4.5f, 0.0f, 0.0f}));
    CHECK(mission.add({0.5f, 0.0f, 0.0f}));
    CHECK(mission.size() == 3);

    constexpr float kTolM = 0.4f;
    constexpr int kMaxSteps = 12000;  // 120 с — защита от зависания
    ScenarioInput in = armed_input();
    in.position_hold = true;

    float visited[WaypointMission::kMaxWaypoints] = {};
    size_t n_visited = 0;
    int steps = 0;
    while (!mission.done() && steps < kMaxSteps) {
        const Waypoint *wp = mission.current();
        in.target_m[0] = wp->x_m;
        in.target_m[1] = wp->y_m;
        in.target_m[2] = wp->z_m;
        veh.step(in, kDt);
        ++steps;
        if (mission.advance_if_reached(veh.estimate().position_m, kTolM)) {
            visited[n_visited++] = wp->x_m;
        }
    }

    CHECK(mission.done());          // миссия пройдена за отведённое время
    CHECK(n_visited == 3);
    CHECK_NEAR(visited[0], 2.0, 1e-6);   // точки — по порядку
    CHECK_NEAR(visited[1], 4.5, 1e-6);
    CHECK_NEAR(visited[2], 0.5, 1e-6);

    // Дожим последней точки: удержание продолжается — замираем у цели
    // (тяга односторонняя, ветер — «тормоз»: стационарное смещение ~0.1 м).
    in.target_m[0] = 0.5f;
    in.target_m[1] = 0.0f;
    in.target_m[2] = 0.0f;
    run_steps(veh, in, 2000);
    CHECK_NEAR(veh.state().x_m, 0.5, 0.35);
    CHECK_NEAR(veh.state().vx_mps, 0.0, 0.15);
    CHECK_NEAR(veh.state().y_m, 0.0, 1e-9);
    CHECK_NEAR(veh.state().z_m, 0.0, 1e-9);
}

// 3. Побитовая воспроизводимость: два прогона одного сценария (порывы ветра
//    с seed, импульсы, смена цели, потеря UWB) идентичны побитово.
TEST(hold_and_mission_scenario_is_bitwise_reproducible)
{
    Params p = headwind_params(-0.25);
    p.wind_gust_mps = 0.2;   // порывы — ГСЧ с seed (детерминированный)
    p.wind_gust_tau_s = 2.0;
    p.wind_seed = 42;

    Physics physics_a(p);
    Vehicle veh_a(physics_a);
    ScriptSnapshots a;
    run_scripted(physics_a, veh_a, a);

    Physics physics_b(p);
    Vehicle veh_b(physics_b);
    ScriptSnapshots b;
    run_scripted(physics_b, veh_b, b);

    for (size_t i = 0; i < 5; ++i) {
        CHECK(states_equal(a.snap[i], b.snap[i]));
    }
}

int main()
{
    return testfw::run_all();
}
