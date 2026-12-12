// Инварианты и устойчивость 6-DOF физики (этап Б): норма кватерниона,
// симметрия, интегральная стабильность на длинных прогонах, детерминизм,
// ветер (постоянный + порывы), добавленные массы.
//
// Физика компилируется в этот translation unit напрямую: по AGENTS.md в
// tests/CMakeLists.txt допустима лишь одна строка регистрации теста, поэтому
// implementation-файл подключается здесь.

#include "../sim/physics/physics.hpp"
#include "../sim/physics/physics.cpp"

#include "test_framework.hpp"

#include <cmath>

namespace {

using blimp::sim::MotorCommands;
using blimp::sim::Params;
using blimp::sim::Physics;
using blimp::sim::PhysicsState;

constexpr double kDt = 0.001;  // фиксированный шаг, 1 мс

double quat_norm(const PhysicsState &s)
{
    return std::sqrt(s.qw * s.qw + s.qx * s.qx + s.qy * s.qy + s.qz * s.qz);
}

bool state_equal(const PhysicsState &a, const PhysicsState &b)
{
    return a.x_m == b.x_m && a.y_m == b.y_m && a.z_m == b.z_m &&
           a.yaw_rad == b.yaw_rad && a.vx_mps == b.vx_mps &&
           a.vy_mps == b.vy_mps && a.vz_mps == b.vz_mps &&
           a.yaw_rate_rps == b.yaw_rate_rps && a.roll_rad == b.roll_rad &&
           a.pitch_rad == b.pitch_rad && a.qw == b.qw && a.qx == b.qx &&
           a.qy == b.qy && a.qz == b.qz && a.roll_rate_rps == b.roll_rate_rps &&
           a.pitch_rate_rps == b.pitch_rate_rps;
}

bool finite_state(const PhysicsState &s)
{
    return std::isfinite(s.x_m) && std::isfinite(s.y_m) && std::isfinite(s.z_m) &&
           std::isfinite(s.yaw_rad) && std::isfinite(s.vx_mps) &&
           std::isfinite(s.vy_mps) && std::isfinite(s.vz_mps) &&
           std::isfinite(s.yaw_rate_rps) && std::isfinite(s.roll_rad) &&
           std::isfinite(s.pitch_rad) && std::isfinite(s.qw) &&
           std::isfinite(s.qx) && std::isfinite(s.qy) && std::isfinite(s.qz) &&
           std::isfinite(s.roll_rate_rps) && std::isfinite(s.pitch_rate_rps);
}

// Нагруженный сценарий: крен/тангаж/рыскание, скорости, асимметричная тяга.
PhysicsState loaded_state()
{
    PhysicsState s0;
    s0.x_m = 1.0;
    s0.y_m = -2.0;
    s0.z_m = 0.5;
    s0.roll_rad = 0.3;
    s0.pitch_rad = 0.2;
    s0.yaw_rad = -0.7;
    s0.roll_rate_rps = 0.1;
    s0.pitch_rate_rps = -0.2;
    s0.yaw_rate_rps = 0.3;
    s0.vx_mps = 1.0;
    s0.vy_mps = 0.5;
    s0.vz_mps = -0.3;
    return s0;
}

MotorCommands asymmetric_commands()
{
    MotorCommands cmd;
    cmd.m[0] = 0.5f;
    cmd.m[1] = -0.3f;
    cmd.m[2] = 0.7f;
    cmd.m[3] = 0.1f;
    return cmd;
}

}  // namespace

// 1. Инвариант кватерниона: норма = 1 на каждом шаге (произвольные
// начальные условия + тяга + ветер с порывами).
TEST(quaternion_norm_stays_unit)
{
    Params p;
    p.wind_x_mps = 1.5;
    p.wind_y_mps = -0.7;
    p.wind_gust_mps = 2.0;
    p.wind_seed = 7;
    Physics sim(p);
    sim.set_state(loaded_state());
    sim.set_commands(asymmetric_commands());

    for (int i = 0; i < 20000; ++i) {  // 20 с
        sim.step(kDt);
        CHECK_NEAR(quat_norm(sim.state()), 1.0, 1e-9);
    }
}

// 2. Симметрия: зеркальные начальные условия (y -> -y) дают зеркальную
// траекторию (крен/рыскание меняют знак, тангаж/высота совпадают).
TEST(mirror_symmetry)
{
    Params p;  // ЦП на оси x-z, геометрия моторов симметрична
    Physics sim_a(p);
    Physics sim_b(p);

    PhysicsState a;
    a.roll_rad = 0.3;
    a.pitch_rad = 0.2;
    a.yaw_rad = 0.1;
    a.roll_rate_rps = 0.1;
    a.pitch_rate_rps = -0.2;
    a.yaw_rate_rps = 0.3;
    a.vx_mps = 0.5;
    a.vy_mps = 0.4;
    a.vz_mps = -0.2;
    PhysicsState b = a;  // зеркало: y -> -y (крен/рыскание/боковая скорость)
    b.roll_rad = -a.roll_rad;
    b.yaw_rad = -a.yaw_rad;
    b.roll_rate_rps = -a.roll_rate_rps;
    b.yaw_rate_rps = -a.yaw_rate_rps;
    b.vy_mps = -a.vy_mps;

    sim_a.set_state(a);
    sim_b.set_state(b);

    for (int i = 0; i < 5000; ++i) {  // 5 с
        sim_a.step(kDt);
        sim_b.step(kDt);
        if ((i + 1) % 100 == 0) {
            const PhysicsState &sa = sim_a.state();
            const PhysicsState &sb = sim_b.state();
            CHECK_NEAR(sa.roll_rad, -sb.roll_rad, 1e-12);
            CHECK_NEAR(sa.pitch_rad, sb.pitch_rad, 1e-12);
            CHECK_NEAR(sa.yaw_rad, -sb.yaw_rad, 1e-12);
            CHECK_NEAR(sa.x_m, sb.x_m, 1e-12);
            CHECK_NEAR(sa.y_m, -sb.y_m, 1e-12);
            CHECK_NEAR(sa.z_m, sb.z_m, 1e-12);
        }
    }
}

// 3. Интегральная стабильность + детерминизм: 60 с шагом 1 мс со всеми
// включёнными эффектами — состояние конечно, ограничено, |q| = 1; два
// одинаковых прогона бит-в-бит совпадают.
TEST(long_run_stability_and_determinism)
{
    Params p;
    p.wind_x_mps = 2.0;
    p.wind_y_mps = -1.0;
    p.wind_z_mps = 0.3;
    p.wind_gust_mps = 3.0;
    p.wind_seed = 42;
    p.added_mass_x_kg = 0.4;
    p.added_mass_y_kg = 0.5;
    p.added_mass_z_kg = 0.3;
    p.added_inertia_roll_kgm2 = 0.2;
    p.added_inertia_pitch_kgm2 = 0.3;
    p.added_inertia_yaw_kgm2 = 0.1;

    Physics sim_a(p);
    Physics sim_b(p);
    sim_a.set_state(loaded_state());
    sim_b.set_state(loaded_state());
    const MotorCommands cmd = asymmetric_commands();
    sim_a.set_commands(cmd);
    sim_b.set_commands(cmd);

    for (int i = 0; i < 60000; ++i) {  // 60 с
        sim_a.step(kDt);
        sim_b.step(kDt);
    }

    const PhysicsState &s = sim_a.state();
    CHECK(finite_state(s));
    CHECK_NEAR(quat_norm(s), 1.0, 1e-9);
    CHECK(std::fabs(s.vx_mps) < 50.0);
    CHECK(std::fabs(s.vy_mps) < 50.0);
    CHECK(std::fabs(s.vz_mps) < 50.0);
    CHECK(std::fabs(s.roll_rate_rps) < 50.0);
    CHECK(std::fabs(s.pitch_rate_rps) < 50.0);
    CHECK(std::fabs(s.yaw_rate_rps) < 50.0);
    CHECK(std::fabs(s.x_m) < 1e4);
    CHECK(std::fabs(s.y_m) < 1e4);
    CHECK(std::fabs(s.z_m) < 1e4);

    CHECK(state_equal(sim_a.state(), sim_b.state()));  // детерминизм
}

// 4. Ветер: без тяги тело разгоняется до скорости ветра (сопротивление
// от скорости относительно воздуха стремится к нулю).
TEST(steady_wind_converges_to_wind_speed)
{
    Params p;
    p.wind_x_mps = 3.0;
    p.wind_y_mps = -1.0;
    p.wind_z_mps = 0.5;
    p.wind_gust_mps = 0.0;
    Physics sim(p);

    for (int i = 0; i < 60000; ++i) {  // 60 с
        sim.step(kDt);
    }

    const PhysicsState &s = sim.state();
    CHECK_NEAR(s.vx_mps, p.wind_x_mps, 1e-6);
    CHECK_NEAR(s.vy_mps, p.wind_y_mps, 1e-6);
    CHECK_NEAR(s.vz_mps, p.wind_z_mps, 1e-6);
}

// 5. Порывы ветра: детерминированы seed'ом, ограничены амплитудой,
// другой seed даёт другую траекторию.
TEST(gusts_deterministic_and_bounded)
{
    Params p;
    p.wind_x_mps = 1.0;
    p.wind_gust_mps = 2.0;
    p.wind_gust_tau_s = 1.5;
    p.wind_seed = 42;
    Params p_other = p;
    p_other.wind_seed = 43;

    Physics sim_a(p);
    Physics sim_b(p);      // тот же seed — та же траектория
    Physics sim_c(p_other);  // другой seed

    double max_gust = 0.0;
    bool seeds_differ = false;
    for (int i = 0; i < 10000; ++i) {  // 10 с
        sim_a.step(kDt);
        sim_b.step(kDt);
        sim_c.step(kDt);

        CHECK(sim_a.wind().x_mps == sim_b.wind().x_mps &&
              sim_a.wind().y_mps == sim_b.wind().y_mps &&
              sim_a.wind().z_mps == sim_b.wind().z_mps);
        max_gust = std::max(max_gust, std::fabs(sim_a.wind().x_mps - p.wind_x_mps));
        if (!state_equal(sim_a.state(), sim_c.state())) {
            seeds_differ = true;
        }
    }

    CHECK(state_equal(sim_a.state(), sim_b.state()));  // детерминизм по seed
    CHECK(seeds_differ);                               // другой seed — другой прогон
    CHECK(max_gust > 0.1);                             // порывы есть
    CHECK(max_gust <= p.wind_gust_mps + 1e-12);        // |порыв| <= амплитуды
}

// 6. Добавленные массы: замедляют разгон (эффективная инерция m + a).
TEST(added_mass_slows_acceleration)
{
    Params p_plain;
    Params p_added = p_plain;
    p_added.added_mass_x_kg = 1.0;

    Physics sim_plain(p_plain);
    Physics sim_added(p_added);

    MotorCommands cmd;
    cmd.m[0] = cmd.m[1] = cmd.m[2] = cmd.m[3] = 0.5f;
    sim_plain.set_commands(cmd);
    sim_added.set_commands(cmd);

    sim_plain.step(kDt);
    sim_added.step(kDt);

    // Первый шаг: dv = thrust / (m + a) * dt.
    const double thrust_total = 4.0 * 0.5 * p_plain.thrust_max_n;
    CHECK_NEAR(sim_plain.state().vx_mps,
               thrust_total / p_plain.mass_kg * kDt, 1e-12);
    CHECK_NEAR(sim_added.state().vx_mps,
               thrust_total / (p_added.mass_kg + p_added.added_mass_x_kg) * kDt,
               1e-12);
    CHECK(sim_added.state().vx_mps < sim_plain.state().vx_mps);
}

int main()
{
    return testfw::run_all();
}
