// Валидационные тесты 6-DOF физики (этап Б), software-plan.md §3.1:
// энергия (сохранение в изолированной системе / диссипация) и равновесие
// (маятник ЦМ/ЦП возвращает крен/тангаж к горизонту, точка равновесия
// соответствует расчётной).
//
// Физика компилируется в этот translation unit напрямую: по AGENTS.md в
// tests/CMakeLists.txt допустима лишь одна строка регистрации теста, поэтому
// implementation-файл подключается здесь.

#include "../sim/physics/physics.hpp"
#include "../sim/physics/physics.cpp"

#include "test_framework.hpp"

#include <algorithm>
#include <cmath>

namespace {

using blimp::sim::MotorCommands;
using blimp::sim::Params;
using blimp::sim::Physics;
using blimp::sim::PhysicsState;

constexpr double kDt = 0.001;  // фиксированный шаг, 1 мс

// --- Тестовая модель энергии (независима от physics.cpp) ---
// E = KE(с добавленными массами) + U маятника ЦМ/ЦП + U плавучести.
// U посчитана в калибровке U=0 в точке устойчивого равновесия (ЦП над ЦМ).

struct Q {
    double w, x, y, z;
};
struct V {
    double x, y, z;
};

Q q_of(const PhysicsState &s) { return {s.qw, s.qx, s.qy, s.qz}; }

V cross(const V &a, const V &b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

// Поворот: ося корпуса -> мир (векторный вид формулы q v q*).
V rotate_body_to_world(const Q &q, const V &v)
{
    const V qv{q.x, q.y, q.z};
    const V t = cross(qv, v);
    const V t2 = cross(qv, t);
    return {v.x + 2.0 * (q.w * t.x + t2.x),
            v.y + 2.0 * (q.w * t.y + t2.y),
            v.z + 2.0 * (q.w * t.z + t2.z)};
}

V rotate_world_to_body(const Q &q, const V &v)
{
    return rotate_body_to_world({q.w, -q.x, -q.y, -q.z}, v);
}

double total_energy(const PhysicsState &s, const Params &p)
{
    // Кинетическая: поступательная (с добавленными массами) + вращательная.
    const V v_b = rotate_world_to_body(q_of(s), {s.vx_mps, s.vy_mps, s.vz_mps});
    const double mx = p.mass_kg + p.added_mass_x_kg;
    const double my = p.mass_kg + p.added_mass_y_kg;
    const double mz = p.mass_kg + p.added_mass_z_kg;
    const double ke_t =
        0.5 * (mx * v_b.x * v_b.x + my * v_b.y * v_b.y + mz * v_b.z * v_b.z);

    const double px = s.roll_rate_rps, py = s.pitch_rate_rps,
                 pz = s.yaw_rate_rps;
    const double ixx = p.roll_inertia_kgm2 + p.added_inertia_roll_kgm2;
    const double iyy = p.pitch_inertia_kgm2 + p.added_inertia_pitch_kgm2;
    const double izz = p.yaw_inertia_kgm2 + p.added_inertia_yaw_kgm2;
    const double ke_r =
        0.5 * (ixx * px * px + iyy * py * py + izz * pz * pz +
               2.0 * p.inertia_xy_kgm2 * px * py +
               2.0 * p.inertia_xz_kgm2 * px * pz +
               2.0 * p.inertia_yz_kgm2 * py * pz);

    // Потенциал: маятник ЦМ/ЦП (U=0: ЦП строго над ЦМ) + избыток плавучести.
    const double b_total = p.mass_kg * p.gravity_mps2 + p.buoyancy_n;
    const V cb_world = rotate_body_to_world(q_of(s),
                                            {p.cb_x_m, p.cb_y_m, p.cb_z_m});
    const double cb_len =
        std::sqrt(p.cb_x_m * p.cb_x_m + p.cb_y_m * p.cb_y_m +
                  p.cb_z_m * p.cb_z_m);
    const double u = b_total * (cb_len - cb_world.z) - p.buoyancy_n * s.z_m;

    return ke_t + ke_r + u;
}

// Общее начальное состояние: крен/тангаж/рыскание + поступательная скорость.
PhysicsState perturbed_state()
{
    PhysicsState s0;
    s0.roll_rad = 0.25;
    s0.pitch_rad = -0.15;
    s0.roll_rate_rps = 0.2;
    s0.pitch_rate_rps = -0.15;
    s0.yaw_rate_rps = 0.1;
    s0.vx_mps = 0.4;
    s0.vy_mps = -0.2;
    s0.vz_mps = 0.3;
    return s0;
}

// Параметры изолированной системы: без тяги, сопротивления, демпфирования и
// ветра — силы/моменты консервативны (маятник ЦМ/ЦП), добавленные массы
// ненулевые.
Params isolated_params()
{
    Params p;
    p.drag_lin_x = p.drag_lin_y = p.drag_lin_z = 0.0;
    p.drag_quad_x = p.drag_quad_y = p.drag_quad_z = 0.0;
    p.yaw_damp_lin = p.yaw_damp_quad = 0.0;
    p.roll_damp_lin = p.roll_damp_quad = 0.0;
    p.pitch_damp_lin = p.pitch_damp_quad = 0.0;
    p.buoyancy_n = 0.0;
    p.added_mass_x_kg = 0.4;
    p.added_mass_y_kg = 0.5;
    p.added_mass_z_kg = 0.3;
    p.added_inertia_roll_kgm2 = 0.2;
    p.added_inertia_pitch_kgm2 = 0.3;
    p.added_inertia_yaw_kgm2 = 0.1;
    p.cb_x_m = 0.0;
    p.cb_y_m = 0.1;
    p.cb_z_m = 0.1;
    p.wind_gust_mps = 0.0;
    return p;
}

}  // namespace

// 1. Энергия: изолированная система (без тяги/внешних сил) сохраняет
// полную энергию (кинетика с добавленными массами + потенциал маятника).
TEST(energy_conserved_in_isolated_system)
{
    const Params p = isolated_params();
    Physics sim(p);
    sim.set_state(perturbed_state());

    const double e0 = total_energy(sim.state(), p);
    CHECK(e0 > 0.0);

    double max_dev = 0.0;
    for (int i = 0; i < 30000; ++i) {  // 30 с
        sim.step(kDt);
        const double e = total_energy(sim.state(), p);
        max_dev = std::max(max_dev, std::fabs(e - e0));
    }

    // Полная энергия не имеет векового дрейфа: отклонение — только ошибка
    // интегрирования (semi-implicit Euler, ~0.05% на этих параметрах).
    // Без связывающего члена (момент Манка) в вращательном уравнении
    // дрейф был бы ~1.4% — тест его ловит.
    CHECK(max_dev < 0.002 * e0);
    CHECK_NEAR(total_energy(sim.state(), p), e0, 0.002 * e0);
}

// 2. Энергия: сильная анизотропия добавленных масс — чувствительный
// вариант к связывающему члену (момент Манка): без него дрейф ~90% за 30 с.
TEST(energy_conserved_with_anisotropic_added_mass)
{
    Params p = isolated_params();
    p.added_mass_x_kg = 0.0;
    p.added_mass_y_kg = 3.0;
    p.added_mass_z_kg = 0.0;

    Physics sim(p);
    sim.set_state(perturbed_state());

    const double e0 = total_energy(sim.state(), p);
    CHECK(e0 > 0.0);

    double max_dev = 0.0;
    for (int i = 0; i < 30000; ++i) {  // 30 с
        sim.step(kDt);
        const double e = total_energy(sim.state(), p);
        max_dev = std::max(max_dev, std::fabs(e - e0));
    }

    // Только ошибка интегрирования (~0.3% на этих параметрах); при
    // отсутствии момент Манка отклонение было бы ~90%.
    CHECK(max_dev < 0.01 * e0);
    CHECK_NEAR(total_energy(sim.state(), p), e0, 0.01 * e0);
}

// 3. Диссипация: с сопротивлением/демпфированием энергия монотонно (по
// окнам) убывает и гаснет, система успокаивается в равновесии.
TEST(energy_dissipates_with_drag)
{
    Params p = isolated_params();
    p.drag_lin_x = 0.5;  // силы диссипации включены
    p.drag_lin_y = 0.8;
    p.drag_lin_z = 1.0;
    p.drag_quad_x = 0.8;
    p.drag_quad_y = 1.2;
    p.drag_quad_z = 1.5;
    p.yaw_damp_lin = 0.4;
    p.yaw_damp_quad = 0.3;
    p.roll_damp_lin = 0.4;
    p.roll_damp_quad = 0.3;
    p.pitch_damp_lin = 0.4;
    p.pitch_damp_quad = 0.3;

    Physics sim(p);
    sim.set_state(perturbed_state());

    const double e0 = total_energy(sim.state(), p);
    CHECK(e0 > 0.0);

    double prev_window = e0;
    for (int i = 0; i < 60000; ++i) {  // 60 с
        sim.step(kDt);
        const double e = total_energy(sim.state(), p);
        CHECK(e < e0 + 1e-9 * e0);  // энергия не превышает начальную
        if ((i + 1) % 1000 == 0) {  // монотонность по окнам 1 с
            CHECK(e <= prev_window + 1e-9 * e0);
            prev_window = e;
        }
    }

    CHECK(prev_window < 0.01 * e0);  // энергия практически погасла

    const PhysicsState &s = sim.state();
    CHECK(std::fabs(s.roll_rate_rps) < 1e-3);
    CHECK(std::fabs(s.pitch_rate_rps) < 1e-3);
    CHECK(std::fabs(s.yaw_rate_rps) < 1e-3);
    CHECK(std::fabs(s.vx_mps) < 1e-3);
    CHECK(std::fabs(s.vy_mps) < 1e-3);
    CHECK(std::fabs(s.vz_mps) < 1e-3);
}

// 4. Равновесие: ЦП над ЦМ — маятник возвращает крен/тангаж к горизонту.
TEST(pendulum_returns_to_level)
{
    Params p;
    p.cb_x_m = 0.0;
    p.cb_y_m = 0.0;
    p.cb_z_m = 0.1;
    p.roll_damp_lin = 4.0;  // сильное демпфирование — быстрый вывод в равновесие
    p.roll_damp_quad = 1.0;
    p.pitch_damp_lin = 4.0;
    p.pitch_damp_quad = 1.0;

    Physics sim(p);
    PhysicsState s0;
    s0.roll_rad = 0.4;
    s0.pitch_rad = -0.3;
    s0.roll_rate_rps = 0.1;
    s0.pitch_rate_rps = -0.1;
    sim.set_state(s0);

    for (int i = 0; i < 20000; ++i) {  // 20 с
        sim.step(kDt);
    }

    const PhysicsState &s = sim.state();
    CHECK_NEAR(s.roll_rad, 0.0, 1e-3);   // крен к горизонту
    CHECK_NEAR(s.pitch_rad, 0.0, 1e-3);  // тангаж к горизонту
    CHECK_NEAR(s.roll_rate_rps, 0.0, 1e-3);
    CHECK_NEAR(s.pitch_rate_rps, 0.0, 1e-3);
}

// 5. Равновесие: точка равновесия соответствует расчётной — тело
// ориентируется так, что ЦП строго над ЦМ (крен = atan2(cb_y, cb_z)).
TEST(pendulum_equilibrium_matches_calculated_angle)
{
    Params p;
    p.cb_x_m = 0.0;
    p.cb_y_m = 0.1;
    p.cb_z_m = 0.3;
    p.roll_damp_lin = 4.0;
    p.roll_damp_quad = 1.0;
    p.pitch_damp_lin = 4.0;
    p.pitch_damp_quad = 1.0;

    // Расчётная точка равновесия: вектор ЦМ->ЦП (0, cb_y, cb_z) в мировых
    // осях должен смотреть вверх -> крен atan2(cb_y, cb_z), тангаж 0.
    const double roll_eq = std::atan2(p.cb_y_m, p.cb_z_m);
    CHECK(roll_eq > 0.1);  // ненулевой, проверяем не только ноль

    Physics sim(p);
    PhysicsState s0;
    s0.roll_rad = 0.0;      // отклонён от равновесия
    s0.pitch_rad = 0.2;
    s0.roll_rate_rps = -0.15;
    sim.set_state(s0);

    for (int i = 0; i < 10000; ++i) {  // 10 с
        sim.step(kDt);
    }

    const PhysicsState &s = sim.state();
    CHECK_NEAR(s.roll_rad, roll_eq, 1e-3);
    CHECK_NEAR(s.pitch_rad, 0.0, 1e-3);
    CHECK_NEAR(s.roll_rate_rps, 0.0, 1e-3);
    CHECK_NEAR(s.pitch_rate_rps, 0.0, 1e-3);
}

// 6. Маятник: при ЦП НИЖЕ ЦМ равновесие неустойчиво — наклон растёт
// (полярность маятника ЦМ/ЦП правильная).
TEST(inverted_pendulum_is_unstable)
{
    Params p;
    p.cb_x_m = 0.0;
    p.cb_y_m = 0.0;
    p.cb_z_m = -0.1;  // ЦП ниже ЦМ

    Physics sim(p);
    PhysicsState s0;
    s0.roll_rad = 0.05;  // малое начальное отклонение
    sim.set_state(s0);

    for (int i = 0; i < 2000; ++i) {  // 2 с
        sim.step(kDt);
    }

    // Наклон растёт: из 0.05 рад за 2 с (omega_n ~ 1.3 рад/с) уходит > 0.2 рад.
    CHECK(std::fabs(sim.state().roll_rad) > 0.2);
}

int main()
{
    return testfw::run_all();
}
