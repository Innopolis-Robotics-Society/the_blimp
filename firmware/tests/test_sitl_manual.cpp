// Сценарий «полёт от ручек» (issue #16): в цикле сима исполняется настоящий
// код ядра — RC-каналы (стик) -> control (passthrough/manual) -> mixer ->
// моторные команды (MotorOutput: арминг) -> физика -> состояние.
//
// Регрессионный тест, детерминированный: фиксированный dt (100 Гц, как тик
// blimp_sim), без RNG и wall-clock — прогон воспроизводим побитово.
//
// Физика и manual_loop компилируются в этот translation unit напрямую
// (образец — tests/test_physics.cpp): в tests/CMakeLists.txt допустима лишь
// одна строка регистрации теста.
//
// Наблюдаемые эффекты подобраны под физику этапа А (sim/physics): тяга
// моторов — в плоскости корпуса, по z действует только плавучесть, поэтому
// «стик газа вверх» даёт рост координаты x/скорости вперёд (аналог «роста z»
// из формулировки критерия — см. handoff).

#include "../sim/physics/physics.hpp"
#include "../sim/physics/physics.cpp"
#include "../sim/sitl/manual_loop.hpp"
#include "../sim/sitl/manual_loop.cpp"

#include "test_framework.hpp"

#include <cmath>

namespace {

using blimp::sim::ManualLoop;
using blimp::sim::Physics;
using blimp::sim::PhysicsState;
using blimp::sim::rc_channels_from_sticks;

constexpr double kDt = 0.01;  // фиксированный шаг, 100 Гц

// Переключатель арминга, мкс (пороги — core/motors/motor_output.hpp).
constexpr uint16_t kArmSwitchHighUs = 1800;  // >= kArmSwitchUs — арминг
constexpr uint16_t kArmSwitchLowUs = 1000;   // < kDisarmSwitchUs — разарминг

void run_seconds(ManualLoop &loop, const blimp::rc::RcChannels &rc, double seconds)
{
    const int steps = static_cast<int>(seconds / kDt + 0.5);
    for (int i = 0; i < steps; ++i) {
        loop.step(rc, kDt);
    }
}

}  // namespace

// 0. Инъекция каналов: масштаб CRSF (norm = (us - 1500) / 512) соблюдён.
TEST(rc_channels_from_sticks_use_crsf_scale)
{
    const auto rc = rc_channels_from_sticks(0.5f, -0.5f, 1.0f, -1.0f,
                                            kArmSwitchHighUs);
    CHECK(rc.norm[blimp::sim::kRcChRoll] == 0.5f);
    CHECK(rc.norm[blimp::sim::kRcChPitch] == -0.5f);
    CHECK(rc.norm[blimp::sim::kRcChForward] == 1.0f);
    CHECK(rc.norm[blimp::sim::kRcChYaw] == -1.0f);
    CHECK(rc.us[blimp::sim::kRcChRoll] == 1756);   // 1500 + 512 * 0.5
    CHECK(rc.us[blimp::sim::kRcChPitch] == 1244);  // 1500 - 512 * 0.5
    CHECK(rc.us[blimp::sim::kRcChForward] == blimp::rc::kRcUsMax);
    CHECK(rc.us[blimp::sim::kRcChYaw] == blimp::rc::kRcUsMin);
    // Согласованность us/norm по формуле crsf.hpp.
    CHECK_NEAR((rc.us[blimp::sim::kRcChRoll] - 1500.0f) / 512.0f,
               rc.norm[blimp::sim::kRcChRoll], 0.002);
    CHECK(rc.us[BLIMP_RC_ARM_CH - 1] == kArmSwitchHighUs);
}

// 1. Арминг: без поднятого переключателя моторы не крутятся даже на полном
//    стике газа; после арминга тяга пошла.
TEST(arming_gate_blocks_motors_until_switch_is_up)
{
    Physics physics;
    ManualLoop loop(physics);

    // Полный газ, но переключатель арминга внизу — тяги нет.
    auto rc = rc_channels_from_sticks(0.0f, 0.0f, 1.0f, 0.0f, kArmSwitchLowUs);
    run_seconds(loop, rc, 2.0);
    CHECK(!loop.armed());
    for (size_t i = 0; i < blimp::motors::kMotors; ++i) {
        CHECK(loop.throttle(i) == 0);
    }
    CHECK_NEAR(loop.state().x_m, 0.0, 1e-12);
    CHECK_NEAR(loop.state().vx_mps, 0.0, 1e-12);

    // Подняли переключатель (стик не трогали) — тяга пошла, аппарат поехал.
    rc = rc_channels_from_sticks(0.0f, 0.0f, 1.0f, 0.0f, kArmSwitchHighUs);
    run_seconds(loop, rc, 5.0);
    CHECK(loop.armed());
    CHECK(loop.throttle(0) > 1000);
    CHECK(loop.state().vx_mps > 0.5);
    CHECK(loop.state().x_m > 1.0);
}

// 2. Стик газа вверх -> полёт вперёд: рост x и скорости; по симметрии нет
//    бокового дрейфа и поворота, z не трогается (тяга в плоскости корпуса).
TEST(throttle_stick_up_flies_forward)
{
    Physics physics;
    ManualLoop loop(physics);

    const auto rc = rc_channels_from_sticks(0.0f, 0.0f, 1.0f, 0.0f, kArmSwitchHighUs);
    run_seconds(loop, rc, 10.0);

    const PhysicsState &s = loop.state();
    CHECK(loop.armed());
    CHECK(s.x_m > 2.0);       // полёт вперёд (ось корпуса +x)
    CHECK(s.vx_mps > 0.5);
    CHECK_NEAR(s.y_m, 0.0, 1e-12);       // симметрия — нет бокового дрейфа
    CHECK_NEAR(s.yaw_rad, 0.0, 1e-12);   // и нет разворота
    CHECK_NEAR(s.z_m, 0.0, 1e-12);       // z — только плавучесть (0)
}

// 3. Разнонаправленные стики руля -> поворот в противоположные стороны,
//    зеркальные стики дают зеркальную динамику.
TEST(opposite_yaw_sticks_turn_opposite_ways)
{
    Physics physics_r;
    ManualLoop loop_r(physics_r);
    Physics physics_l;
    ManualLoop loop_l(physics_l);

    // Руль вправо/влево при минимальном газе (изолируем рыскание).
    const auto rc_r = rc_channels_from_sticks(0.0f, 0.0f, -1.0f, 1.0f, kArmSwitchHighUs);
    const auto rc_l = rc_channels_from_sticks(0.0f, 0.0f, -1.0f, -1.0f, kArmSwitchHighUs);
    run_seconds(loop_r, rc_r, 2.0);
    run_seconds(loop_l, rc_l, 2.0);

    CHECK(loop_r.state().yaw_rate_rps > 0.2);
    CHECK(loop_r.state().yaw_rad > 0.1);
    CHECK(loop_l.state().yaw_rate_rps < -0.2);
    CHECK(loop_l.state().yaw_rad < -0.1);
    // Симметрия: зеркальные стики — зеркальная динамика.
    CHECK_NEAR(std::fabs(loop_r.state().yaw_rad),
               std::fabs(loop_l.state().yaw_rad), 1e-9);
    CHECK_NEAR(std::fabs(loop_r.state().yaw_rate_rps),
               std::fabs(loop_l.state().yaw_rate_rps), 1e-9);
}

// 4. Нулевые стики (газ вниз, рули в центре) -> успокоение: все скорости
//    гасятся сопротивлением.
TEST(zero_sticks_settle_to_rest)
{
    Physics physics;
    ManualLoop loop(physics);

    // Разгоняемся: газ вверх + руль — есть поступательная и вращательная
    // скорость (руль разворачивает тягу — проверяем модуль скорости).
    auto rc = rc_channels_from_sticks(0.0f, 0.0f, 1.0f, 1.0f, kArmSwitchHighUs);
    run_seconds(loop, rc, 5.0);
    CHECK(std::hypot(loop.state().vx_mps, loop.state().vy_mps) > 0.5);
    CHECK(std::fabs(loop.state().yaw_rate_rps) > 0.2);

    // Стики в ноль -> успокоение.
    rc = rc_channels_from_sticks(0.0f, 0.0f, -1.0f, 0.0f, kArmSwitchHighUs);
    run_seconds(loop, rc, 30.0);

    const PhysicsState &s = loop.state();
    CHECK(std::fabs(s.vx_mps) < 0.01);
    CHECK(std::fabs(s.vy_mps) < 0.01);
    CHECK(std::fabs(s.vz_mps) < 0.01);
    CHECK(std::fabs(s.yaw_rate_rps) < 0.01);
}

// 5. Детерминизм: два одинаковых прогона одной программы ручек идентичны
//    побитово (фиксированный dt, без RNG/wall-clock).
TEST(manual_flight_is_deterministic)
{
    Physics physics_a;
    ManualLoop loop_a(physics_a);
    Physics physics_b;
    ManualLoop loop_b(physics_b);

    // Программа ручек: разгон с рулем, доворот, сброс стиков.
    const blimp::rc::RcChannels program[] = {
        rc_channels_from_sticks(0.0f, 0.0f, 0.6f, -0.3f, kArmSwitchHighUs),
        rc_channels_from_sticks(0.1f, -0.1f, 1.0f, 0.5f, kArmSwitchHighUs),
        rc_channels_from_sticks(0.0f, 0.0f, -1.0f, 0.0f, kArmSwitchHighUs),
    };

    for (const auto &rc : program) {
        for (int i = 0; i < 300; ++i) {  // 3 с на фазу
            loop_a.step(rc, kDt);
            loop_b.step(rc, kDt);
        }
        const PhysicsState &a = loop_a.state();
        const PhysicsState &b = loop_b.state();
        CHECK(a.x_m == b.x_m);
        CHECK(a.y_m == b.y_m);
        CHECK(a.z_m == b.z_m);
        CHECK(a.yaw_rad == b.yaw_rad);
        CHECK(a.vx_mps == b.vx_mps);
        CHECK(a.vy_mps == b.vy_mps);
        CHECK(a.vz_mps == b.vz_mps);
        CHECK(a.yaw_rate_rps == b.yaw_rate_rps);
    }
}

int main()
{
    return testfw::run_all();
}
