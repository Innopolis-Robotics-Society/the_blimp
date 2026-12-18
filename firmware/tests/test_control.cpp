#include "test_framework.hpp"

#include <cmath>

#include "core/control/control.hpp"

using blimp::control::Controller;
using blimp::control::Setpoint;
using blimp::estimator::State;

// 1. Ручной режим — passthrough: выход == вход.
TEST(manual_mode_passes_axes_through)
{
    Controller ctl;
    State st;
    Setpoint sp;
    sp.position_hold = false;
    sp.manual.forward = 0.5f;
    sp.manual.roll = -0.25f;
    sp.manual.pitch = 0.1f;
    sp.manual.yaw = -1.0f;

    const blimp::mixer::Axes out = ctl.update(st, sp, 0.01f);
    CHECK_NEAR(out.forward, 0.5f, 1e-6);
    CHECK_NEAR(out.roll, -0.25f, 1e-6);
    CHECK_NEAR(out.pitch, 0.1f, 1e-6);
    CHECK_NEAR(out.yaw, -1.0f, 1e-6);
}

// 2. Направление position hold: ошибка позиции вперёд → forward > 0,
//    назад → forward < 0.
TEST(position_hold_direction_follows_position_error)
{
    Controller ctl;
    State st;  // покой в начале координат
    Setpoint sp;
    sp.position_hold = true;

    sp.target_m[0] = 1.0f;  // цель впереди
    blimp::mixer::Axes out = ctl.update(st, sp, 0.01f);
    CHECK(out.forward > 0.0f);

    sp.target_m[0] = -1.0f;  // цель позади
    out = ctl.update(st, sp, 0.01f);
    CHECK(out.forward < 0.0f);
}

// 3. Насыщение: огромные ошибки → все выходы ограничены [-1, 1].
TEST(huge_errors_saturate_at_unit_limit)
{
    Controller ctl;
    State st;
    Setpoint sp;
    sp.position_hold = true;

    // Первый тик — захват курса (yaw = 0).
    blimp::mixer::Axes out = ctl.update(st, sp, 0.01f);
    CHECK_NEAR(out.yaw, 0.0f, 1e-6);

    // Огромные ошибки позиции/скорости и «бешеная» ориентация.
    sp.target_m[0] = 1e6f;
    sp.target_m[1] = -1e6f;
    sp.target_m[2] = 1e6f;
    st.velocity_mps[0] = -500.0f;
    st.velocity_mps[1] = 500.0f;
    st.velocity_mps[2] = -500.0f;
    st.attitude.roll_rad = 3.0f;
    st.attitude.pitch_rad = -3.0f;
    st.attitude.yaw_rad = -3.0f;

    for (int i = 0; i < 1000; ++i) {
        out = ctl.update(st, sp, 0.01f);
        CHECK(std::fabs(out.forward) <= 1.0f);
        CHECK(std::fabs(out.roll) <= 1.0f);
        CHECK(std::fabs(out.pitch) <= 1.0f);
        CHECK(std::fabs(out.yaw) <= 1.0f);
    }
    // Насыщение действительно достигнуто, а не «просто маленькие числа».
    CHECK_NEAR(out.forward, 1.0f, 1e-6);
    CHECK_NEAR(std::fabs(out.yaw), 1.0f, 1e-6);
}

// 4. Анти-windup: при длительной ошибке интегратор не растёт без ограничений.
TEST(anti_windup_bounds_integrator_under_persistent_error)
{
    Controller ctl;
    State st;
    Setpoint sp;
    sp.position_hold = true;

    // Захват курса (yaw = 0), затем постоянная ошибка курса +0.2 рад.
    ctl.update(st, sp, 0.01f);
    st.attitude.yaw_rad = -0.2f;

    blimp::mixer::Axes out;
    for (int i = 0; i < 5000; ++i) {
        out = ctl.update(st, sp, 0.01f);
    }
    const float i_limit = ctl.params().yaw.i_limit;
    CHECK(ctl.yaw_pid().integrator() <= i_limit + 1e-6f);
    CHECK(out.yaw <= 1.0f + 1e-6f);

    // Дальше интегратор не растёт вовсе (упёрся в предел).
    const float integrator_before = ctl.yaw_pid().integrator();
    for (int i = 0; i < 5000; ++i) {
        out = ctl.update(st, sp, 0.01f);
    }
    CHECK_NEAR(ctl.yaw_pid().integrator(), integrator_before, 1e-6);

    // Ошибка, при которой выход насыщен: интегратор не копится (conditional
    // integration), выход зажат ровно в 1.
    Controller ctl2;
    ctl2.update(st, sp, 0.01f);  // захват курса
    st.attitude.yaw_rad = -3.0f;  // ошибка +3 рад
    for (int i = 0; i < 1000; ++i) {
        out = ctl2.update(st, sp, 0.01f);
    }
    CHECK(ctl2.yaw_pid().integrator() <= ctl2.params().yaw.i_limit + 1e-6f);
    CHECK_NEAR(out.yaw, 1.0f, 1e-6);
}

// 5. Курс: положительная ошибка yaw → положительный yaw-выход;
//    нулевая ошибка при покое → нулевые оси.
TEST(yaw_error_sign_and_zero_error_at_rest)
{
    Controller ctl;
    State st;  // покой, всё в нуле
    Setpoint sp;
    sp.position_hold = true;

    // Нулевая ошибка при покое → нулевые оси.
    blimp::mixer::Axes out = ctl.update(st, sp, 0.01f);
    CHECK_NEAR(out.forward, 0.0f, 1e-6);
    CHECK_NEAR(out.roll, 0.0f, 1e-6);
    CHECK_NEAR(out.pitch, 0.0f, 1e-6);
    CHECK_NEAR(out.yaw, 0.0f, 1e-6);

    // Положительная ошибка курса (рыскание отстаёт от цели) → yaw > 0.
    st.attitude.yaw_rad = -0.3f;
    out = ctl.update(st, sp, 0.01f);
    CHECK(out.yaw > 0.0f);

    // И симметрично: отрицательная ошибка → yaw < 0.
    st.attitude.yaw_rad = 0.3f;
    out = ctl.update(st, sp, 0.01f);
    CHECK(out.yaw < 0.0f);
}

int main()
{
    return testfw::run_all();
}
