// mission_host — хостовый раннер миссий для e2e «миссия из браузера» (D3, #28).
//
// Исполняет миссию НАСТОЯЩИМ сценарным контуром сима: scenario_loop::Vehicle
// (control position hold -> mixer -> MotorOutput -> физика 6-DOF) ведёт
// setpoint'ы по точкам WaypointMission с засчётом advance_if_reached — тот же
// контур и та же семантика, что в tests/test_sim_scenarios_hold_mission.cpp.
//
// Это внутренний движок e2e-теста fleet-web (см. tools/fleet/web/simrunner.py):
// заливка точек и старт приходят строками stdin, позиции/прогресс уходят
// строками stdout (позиции — в существующий сим-feed бэкенда
// /api/fleet/position / fleet_report). Протокол:
//
//   stdin:  "origin <x> <y> <z>"      — начальная позиция аппарата (метры);
//           "mission <x y z> ..."     — точки миссии (1..8, полная замена);
//           "run <max_steps> <hold>"  — выполнение (dt 0.01 с) + дожим;
//           "quit"                    — выход.
//   stdout: "ok origin" / "ok mission <n>" / "ok run" / "err ...";
//           "wp <index> <x> <y> <z>"  — точка засчитана (index — следующая);
//           "pos <x> <y> <z>"         — позиция (каждые kPosEverySteps шагов);
//           "done <current> <total>"  — миссия пройдена;
//           "timeout <current> <total>" — max_steps исчерпан, миссия НЕ пройдена;
//           "end <current> <total>"   — прогон завершён (после дожима).
//
// Профиль планарный (управляемы ось x + курс, см. scenario_loop.hpp):
// возмущение — постоянный встречный ветер («тормоз» для возврата к точкам),
// как в tests/test_sim_scenarios_hold_mission.cpp. Детерминированно:
// фиксированный dt 0.01 с, без wall-clock и RNG (порывы ветра выключены).
//
// Сборку выполняет tools/fleet/web/simrunner.py (build_runner):
//   c++ -std=c++20 -O2 -Wall -I<firmware/src> -I<firmware>
//       mission_host.cpp scenario_loop.cpp physics.cpp <core .cpp> -o mission_host

#include "sim/scenarios/scenario_loop.hpp"
#include "sim/scenarios/waypoint_mission.hpp"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {

using blimp::sim::Params;
using blimp::sim::Physics;
using blimp::sim::PhysicsState;
using blimp::sim::scenario::channels_from_sticks;
using blimp::sim::scenario::ScenarioInput;
using blimp::sim::scenario::Vehicle;
using blimp::sim::scenario::Waypoint;
using blimp::sim::scenario::WaypointMission;

constexpr double kDt = 0.01;                // фиксированный шаг, 100 Гц
constexpr double kTolM = 0.4;               // допуск засчёта точки (как в тесте сценариев)
constexpr double kWindXMps = -0.3;          // встречный ветер — «тормоз» возврата
constexpr unsigned kArmSwitchHighUs = 1800; // переключатель арминга поднят
constexpr int kPosEverySteps = 25;          // период выдачи pos, шагов

Params make_params()
{
    Params p;
    p.wind_x_mps = kWindXMps;
    return p;
}

// Входы «взведены» + position hold (как armed_input/hold_input в тесте сценариев).
ScenarioInput hold_input()
{
    ScenarioInput in;
    in.rc = channels_from_sticks(0.0f, 0.0f, 0.0f, 0.0f,
                                 static_cast<uint16_t>(kArmSwitchHighUs));
    in.position_hold = true;
    return in;
}

// Миссия на настоящем сценарном контуре сима (заливка точек + шаги + прогресс).
class MissionHost {
public:
    MissionHost() : physics_(make_params()), vehicle_(physics_) {}

    // Начальная позиция аппарата (метры, как на карте флота).
    void set_origin(double x, double y, double z)
    {
        PhysicsState s = physics_.state();
        s.x_m = x;
        s.y_m = y;
        s.z_m = z;
        physics_.set_state(s);
    }

    // Заливка точек (полная замена списка); false — 0 точек либо больше ёмкости.
    bool load(const double *xyz, size_t n_points)
    {
        if (n_points == 0 || n_points > WaypointMission::kMaxWaypoints) {
            return false;
        }
        WaypointMission fresh;
        for (size_t i = 0; i < n_points; ++i) {
            Waypoint wp;
            wp.x_m = static_cast<float>(xyz[3 * i]);
            wp.y_m = static_cast<float>(xyz[3 * i + 1]);
            wp.z_m = static_cast<float>(xyz[3 * i + 2]);
            if (!fresh.add(wp)) {
                return false;
            }
        }
        mission_ = fresh;
        mission_.reset();
        return true;
    }

    // Один шаг миссии: setpoint = текущая точка (position hold) -> контур
    // ядра -> физика -> засчёт достижения (advance_if_reached, как в
    // тесте сценариев). true — точка засчитана (следующая — index()).
    bool step_mission()
    {
        ScenarioInput in = hold_input();
        const Waypoint *wp = mission_.current();
        if (wp != nullptr) {
            in.target_m[0] = wp->x_m;
            in.target_m[1] = wp->y_m;
            in.target_m[2] = wp->z_m;
            last_target_m_[0] = wp->x_m;
            last_target_m_[1] = wp->y_m;
            last_target_m_[2] = wp->z_m;
        }
        vehicle_.step(in, kDt);
        return mission_.advance_if_reached(vehicle_.estimate().position_m, kTolM);
    }

    // Шаг удержания: position hold продолжается у последней точки (дожим).
    void step_hold()
    {
        ScenarioInput in = hold_input();
        for (size_t i = 0; i < 3; ++i) {
            in.target_m[i] = last_target_m_[i];
        }
        vehicle_.step(in, kDt);
    }

    size_t index() const { return mission_.index(); }
    size_t size() const { return mission_.size(); }
    bool done() const { return mission_.done(); }
    const PhysicsState &state() const { return vehicle_.state(); }

private:
    Physics physics_;
    Vehicle vehicle_;
    WaypointMission mission_;
    float last_target_m_[3] = {0.0f, 0.0f, 0.0f};
};

MissionHost g_host;

void print_pos()
{
    const PhysicsState &s = g_host.state();
    std::printf("pos %.6f %.6f %.6f\n", s.x_m, s.y_m, s.z_m);
}

// "ok ..." / "err ..." — подтверждение команды.
void reply(const char *fmt, ...)
{
    std::va_list args;
    va_start(args, fmt);
    std::vprintf(fmt, args);
    va_end(args);
    std::printf("\n");
    std::fflush(stdout);
}

// Прогон: выполнение точек (не более max_steps) + hold_steps дожима.
void run_mission(int max_steps, int hold_steps)
{
    int steps = 0;
    while (!g_host.done() && steps < max_steps) {
        if (g_host.step_mission()) {
            const PhysicsState &s = g_host.state();
            std::printf("wp %zu %.6f %.6f %.6f\n", g_host.index(),
                        s.x_m, s.y_m, s.z_m);
        }
        ++steps;
        if (steps % kPosEverySteps == 0) {
            print_pos();
        }
    }
    reply(g_host.done() ? "done %zu %zu" : "timeout %zu %zu",
          g_host.index(), g_host.size());
    for (int i = 0; i < hold_steps; ++i) {
        g_host.step_hold();
        if (i % kPosEverySteps == 0) {
            print_pos();
        }
    }
    reply("end %zu %zu", g_host.index(), g_host.size());
    std::fflush(stdout);
}

// "mission x y z x y z ..." -> точки; false — формат нарушен.
bool parse_points(const char *args, double *xyz, size_t *n_points)
{
    const char *p = args;
    size_t n = 0;
    for (;;) {
        while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') {
            ++p;
        }
        if (*p == '\0') {
            break;
        }
        if (n >= 3 * WaypointMission::kMaxWaypoints) {
            return false;  // больше точек, чем ёмкость WaypointMission
        }
        char *end = nullptr;
        const double v = std::strtod(p, &end);
        if (end == p || !std::isfinite(v)) {
            return false;
        }
        xyz[n++] = v;
        p = end;
    }
    if (n % 3 != 0 || n == 0) {
        return false;
    }
    *n_points = n / 3;
    return true;
}

}  // namespace

int main()
{
    std::setvbuf(stdout, nullptr, _IOLBF, 0);  // строки доходят читателю сразу
    char line[4096];
    while (std::fgets(line, sizeof(line), stdin) != nullptr) {
        char cmd[16] = {0};
        const char *args = "";
        if (std::sscanf(line, "%15s", cmd) != 1) {
            continue;  // пустая строка
        }
        const char *sp = std::strpbrk(line, " \t\n");
        if (sp != nullptr) {
            args = sp + 1;
        }
        if (std::strcmp(cmd, "quit") == 0) {
            break;
        }
        if (std::strcmp(cmd, "origin") == 0) {
            double x = 0.0, y = 0.0, z = 0.0;
            if (std::sscanf(args, "%lf %lf %lf", &x, &y, &z) != 3) {
                reply("err origin: нужно 3 числа");
                continue;
            }
            g_host.set_origin(x, y, z);
            reply("ok origin");
            continue;
        }
        if (std::strcmp(cmd, "mission") == 0) {
            double xyz[3 * WaypointMission::kMaxWaypoints] = {};
            size_t n_points = 0;
            if (!parse_points(args, xyz, &n_points)) {
                reply("err mission: нужно 1..%zu точек (x y z)",
                      WaypointMission::kMaxWaypoints);
                continue;
            }
            if (!g_host.load(xyz, n_points)) {
                reply("err mission: точки не приняты");
                continue;
            }
            reply("ok mission %zu", n_points);
            continue;
        }
        if (std::strcmp(cmd, "run") == 0) {
            long max_steps = 0, hold_steps = 0;
            if (std::sscanf(args, "%ld %ld", &max_steps, &hold_steps) != 2 ||
                max_steps <= 0 || hold_steps < 0) {
                reply("err run: нужно max_steps hold_steps");
                continue;
            }
            if (g_host.size() == 0) {
                reply("err run: миссия не залита");
                continue;
            }
            reply("ok run");
            run_mission(static_cast<int>(max_steps),
                        static_cast<int>(hold_steps));
            continue;
        }
        reply("err unknown: %s", cmd);
    }
    return 0;
}
