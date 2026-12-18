// Тесты свойств физики виртуального дирижабля (этап А), software-plan.md §3.1:
// равновесие, симметрия, диссипация, стационарная скорость, момент рыскания.
//
// Физика компилируется в этот translation unit напрямую: по AGENTS.md в
// tests/CMakeLists.txt допустима лишь одна строка регистрации теста, поэтому
// implementation-файл подключается здесь.

#include "../sim/physics/physics.hpp"
#include "../sim/physics/physics.cpp"

#include "test_framework.hpp"

namespace {

using blimp::sim::MotorCommands;
using blimp::sim::Params;
using blimp::sim::Physics;
using blimp::sim::PhysicsState;

constexpr double kDt = 0.001;  // фиксированный шаг, 1 мс

double kinetic_energy(const PhysicsState &s, const Params &p)
{
    const double v2 = s.vx_mps * s.vx_mps + s.vy_mps * s.vy_mps + s.vz_mps * s.vz_mps;
    return 0.5 * p.mass_kg * v2 + 0.5 * p.yaw_inertia_kgm2 * s.yaw_rate_rps * s.yaw_rate_rps;
}

}  // namespace

// 1. Равновесие: нейтральная плавучесть, нулевые команды -> борт в покое.
TEST(equilibrium_neutral_buoyancy_stays_at_rest)
{
    Params p;  // buoyancy_n == 0 — нейтральная плавучесть
    Physics sim(p);

    PhysicsState s0;  // смещён из начала координат, но покоится
    s0.x_m = 1.0;
    s0.y_m = -2.0;
    s0.z_m = 3.0;
    s0.yaw_rad = 0.7;
    sim.set_state(s0);

    for (int i = 0; i < 10000; ++i) {
        sim.step(kDt);  // 10 с
    }

    const PhysicsState &s = sim.state();
    CHECK_NEAR(s.x_m, 1.0, 1e-12);
    CHECK_NEAR(s.y_m, -2.0, 1e-12);
    CHECK_NEAR(s.z_m, 3.0, 1e-12);
    CHECK_NEAR(s.yaw_rad, 0.7, 1e-12);
    CHECK_NEAR(s.vx_mps, 0.0, 1e-12);
    CHECK_NEAR(s.vy_mps, 0.0, 1e-12);
    CHECK_NEAR(s.vz_mps, 0.0, 1e-12);
    CHECK_NEAR(s.yaw_rate_rps, 0.0, 1e-12);
}

// 2. Симметрия: тяга вперёд при симметричной геометрии -> нет бокового дрейфа.
TEST(symmetry_forward_thrust_has_no_lateral_drift)
{
    Physics sim;  // симметричная геометрия моторов по умолчанию

    MotorCommands cmd;
    cmd.m[0] = cmd.m[1] = cmd.m[2] = cmd.m[3] = 0.5f;
    sim.set_commands(cmd);

    for (int i = 0; i < 10000; ++i) {
        sim.step(kDt);  // 10 с
        CHECK_NEAR(sim.state().vy_mps, 0.0, 1e-12);
        CHECK_NEAR(sim.state().yaw_rate_rps, 0.0, 1e-12);
    }

    const PhysicsState &s = sim.state();
    CHECK(s.x_m > 0.0);  // вперёд при этом движется
    CHECK_NEAR(s.y_m, 0.0, 1e-12);
    CHECK_NEAR(s.yaw_rad, 0.0, 1e-12);
    CHECK_NEAR(s.vz_mps, 0.0, 1e-12);
}

// 3. Диссипация: без тяги кинетическая энергия не растёт (сопротивление гасит).
TEST(dissipation_energy_decays_without_thrust)
{
    Physics sim;

    PhysicsState s0;
    s0.vx_mps = 1.0;
    s0.vy_mps = -0.5;
    s0.vz_mps = 0.3;
    s0.yaw_rate_rps = 0.4;
    sim.set_state(s0);

    const double initial_e = kinetic_energy(sim.state(), sim.params());
    CHECK(initial_e > 0.0);

    double prev_e = initial_e;
    for (int i = 0; i < 30000; ++i) {
        sim.step(kDt);  // 30 с
        const double e = kinetic_energy(sim.state(), sim.params());
        CHECK(e <= prev_e + 1e-12);  // энергия монотонно убывает
        prev_e = e;
    }

    CHECK(prev_e < 1e-4 * initial_e);  // практически погасла
    const PhysicsState &s = sim.state();
    CHECK(std::fabs(s.vx_mps) < 0.01);
    CHECK(std::fabs(s.vy_mps) < 0.01);
    CHECK(std::fabs(s.vz_mps) < 0.01);
    CHECK(std::fabs(s.yaw_rate_rps) < 0.01);
}

// 4. Стационарная скорость: при постоянной тяге скорость стремится к лимиту,
// задаваемому квадратичным сопротивлением (линейное + квадратичное = тяга).
TEST(stationary_speed_under_constant_thrust)
{
    Params p;
    Physics sim(p);

    MotorCommands cmd;
    cmd.m[0] = cmd.m[1] = cmd.m[2] = cmd.m[3] = 1.0f;
    sim.set_commands(cmd);

    // Аналитический предел по оси x: lin*v + quad*v^2 = суммарная тяга.
    const double f_total = 4.0 * p.thrust_max_n;
    const double v_lim =
        (-p.drag_lin_x + std::sqrt(p.drag_lin_x * p.drag_lin_x +
                                   4.0 * p.drag_quad_x * f_total)) /
        (2.0 * p.drag_quad_x);

    double prev_v = 0.0;
    for (int i = 0; i < 30000; ++i) {
        sim.step(kDt);  // 30 с
        const double v = sim.state().vx_mps;
        CHECK(v >= prev_v);  // разгон без перепадов
        prev_v = v;
    }

    CHECK_NEAR(sim.state().vx_mps, v_lim, 0.01);
    CHECK_NEAR(sim.state().vy_mps, 0.0, 1e-12);
    CHECK_NEAR(sim.state().yaw_rate_rps, 0.0, 1e-12);
}

// 5. Момент рыскания: разница бортовых тяг даёт правильный знак
// yaw-ускорения (левый борт -> по часовой, правый -> против часовой).
TEST(yaw_moment_sign_from_side_thrust)
{
    // Правый борт (моторы 1, 3): тяга вперёд справа от оси корпуса даёт
    // момент +z (против часовой). За первый шаг yaw_rate = M/I * dt.
    Physics sim_right;
    MotorCommands right;
    right.m[1] = right.m[3] = 1.0f;
    sim_right.set_commands(right);
    sim_right.step(kDt);

    CHECK(sim_right.state().yaw_rate_rps > 0.0);
    const double arm = -sim_right.params().motors[1].pos_y_m;  // 0.35 м
    const double expected =
        2.0 * sim_right.params().thrust_max_n * arm / sim_right.params().yaw_inertia_kgm2 * kDt;
    CHECK_NEAR(sim_right.state().yaw_rate_rps, expected, 1e-12);

    // Левый борт (моторы 0, 2): симметрично, знак момента противоположный.
    Physics sim_left;
    MotorCommands left;
    left.m[0] = left.m[2] = 1.0f;
    sim_left.set_commands(left);
    sim_left.step(kDt);

    CHECK(sim_left.state().yaw_rate_rps < 0.0);
    CHECK_NEAR(sim_left.state().yaw_rate_rps, -expected, 1e-12);
}

int main()
{
    return testfw::run_all();
}
