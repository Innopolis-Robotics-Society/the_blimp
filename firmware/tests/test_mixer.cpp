#include "test_framework.hpp"

#include "core/mixer/mixer.hpp"

using blimp::mixer::Axes;
using blimp::mixer::Mixer;

TEST(identity_matrix_passes_axes_through)
{
    // motor[i] = axis[i]: forward, roll, pitch, yaw.
    const float coeff[Mixer::kMotors][Mixer::kAxes] = {
        {1.0f, 0.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 0.0f, 1.0f},
    };
    Mixer mixer;
    mixer.set_matrix(coeff);

    Axes in;
    in.forward = 0.5f;
    in.roll = -0.25f;
    in.pitch = 1.0f;
    in.yaw = -1.0f;

    float out[Mixer::kMotors] = {};
    mixer.mix(in, out);

    CHECK_NEAR(out[0], 0.5f, 1e-6);
    CHECK_NEAR(out[1], -0.25f, 1e-6);
    CHECK_NEAR(out[2], 1.0f, 1e-6);
    CHECK_NEAR(out[3], -1.0f, 1e-6);
}

TEST(saturates_beyond_unit_range)
{
    // Сумма даёт больше 1 -> constrain до 1.
    const float coeff[Mixer::kMotors][Mixer::kAxes] = {
        {1.0f, 1.0f, 0.0f, 0.0f},
        {1.0f, 1.0f, 0.0f, 0.0f},
        {1.0f, 1.0f, 0.0f, 0.0f},
        {1.0f, 1.0f, 0.0f, 0.0f},
    };
    Mixer mixer;
    mixer.set_matrix(coeff);

    Axes in;
    in.forward = 1.0f;
    in.roll = 1.0f;

    float out[Mixer::kMotors] = {};
    mixer.mix(in, out);

    for (int m = 0; m < Mixer::kMotors; ++m) {
        CHECK_NEAR(out[m], 1.0f, 1e-6);
    }

    // И симметрично в минус.
    in.forward = -1.0f;
    in.roll = -1.0f;
    mixer.mix(in, out);
    for (int m = 0; m < Mixer::kMotors; ++m) {
        CHECK_NEAR(out[m], -1.0f, 1e-6);
    }
}

TEST(zero_matrix_gives_zero_output)
{
    // Явная нулевая матрица (по умолчанию — геометрия сима, см. mixer.hpp).
    const float zero[Mixer::kMotors][Mixer::kAxes] = {};
    Mixer mixer;
    mixer.set_matrix(zero);
    Axes in;
    in.forward = 1.0f;
    in.yaw = -1.0f;

    float out[Mixer::kMotors] = {1.0f, 1.0f, 1.0f, 1.0f};
    mixer.mix(in, out);
    for (int m = 0; m < Mixer::kMotors; ++m) {
        CHECK_NEAR(out[m], 0.0f, 1e-6);
    }
}

int main()
{
    return testfw::run_all();
}

TEST(mixer_default_matrix_matches_sim_geometry)
{
    blimp::mixer::Mixer mixer;
    float out[blimp::mixer::Mixer::kMotors] = {0.0f, 0.0f, 0.0f, 0.0f};

    // Полный вперёд — все моторы.
    blimp::mixer::Axes a;
    a.forward = 1.0f;
    mixer.mix(a, out);
    for (int m = 0; m < 4; ++m) {
        CHECK_NEAR(out[m], 1.0f, 1e-6);
    }

    // Рыскание: правая пара +, левая − (кламп [-1..1]).
    a = blimp::mixer::Axes{};
    a.yaw = 1.0f;
    mixer.mix(a, out);
    CHECK_NEAR(out[0], -1.0f, 1e-6);
    CHECK_NEAR(out[1], 1.0f, 1e-6);
    CHECK_NEAR(out[2], -1.0f, 1e-6);
    CHECK_NEAR(out[3], 1.0f, 1e-6);

    // Смесь: пол-вперёд + пол-рыскания.
    a = blimp::mixer::Axes{};
    a.forward = 0.5f;
    a.yaw = 0.5f;
    mixer.mix(a, out);
    CHECK_NEAR(out[0], 0.0f, 1e-6);
    CHECK_NEAR(out[1], 1.0f, 1e-6);
}
