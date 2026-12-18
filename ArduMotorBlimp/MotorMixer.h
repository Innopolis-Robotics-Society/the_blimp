#pragma once

#include <AP_Math/AP_Math.h>

#include "Parameters.h"

// Allocates a signed forward collective, a signed vertical force and three
// normalised body-torque commands to the six reversible motors.  Positive
// motor output is thrust along that motor's own axis.  The default layout is
// M1 front-left, M2 front-right, M3 rear-left and M4 rear-right pushing up,
// M5 left and M6 right pushing forward (see MixerParams).
class MotorMixer {
public:
    static constexpr uint8_t MOTOR_COUNT = MixerParams::MOTOR_COUNT;
    static constexpr uint8_t AXIS_COUNT = MixerParams::AXIS_COUNT;

    // Column order of the MIX_Mn_* matrix.
    enum Axis : uint8_t {
        AXIS_COLLECTIVE = 0, // forward force, MIX_Mn_FWD
        AXIS_VERTICAL = 1,   // upward force, MIX_Mn_UP
        AXIS_ROLL = 2,
        AXIS_PITCH = 3,
        AXIS_YAW = 4,
    };

    struct Command {
        float collective = 0.0f;
        float vertical = 0.0f;
        float roll = 0.0f;
        float pitch = 0.0f;
        float yaw = 0.0f;

        constexpr Command(float collective_in = 0.0f,
                          float vertical_in = 0.0f,
                          float roll_in = 0.0f,
                          float pitch_in = 0.0f,
                          float yaw_in = 0.0f) :
            collective(collective_in),
            vertical(vertical_in),
            roll(roll_in),
            pitch(pitch_in),
            yaw(yaw_in)
        {}
    };

    struct Coefficients {
        float motor[MOTOR_COUNT][AXIS_COUNT] {};
    };

    struct Result {
        float motor[MOTOR_COUNT] {};
        float achieved_collective = 0.0f;
        float achieved_vertical = 0.0f;
        float achieved_roll = 0.0f;
        float achieved_pitch = 0.0f;
        float achieved_yaw = 0.0f;
        float attitude_scale = 1.0f;
        bool collective_limited = false;
        bool vertical_limited = false;
        bool attitude_limited = false;
        bool valid = false;
    };

    explicit MotorMixer(const ParametersG2 &params) : _params(params) {}

    // Allocate using the live parameter matrix and retain the result for the
    // motor-output task.
    const Result &allocate(const Command &command);

    void reset();

    const Result &result() const { return _result; }
    const float *outputs() const { return _result.motor; }
    float output(uint8_t motor_index) const;

    // Pure helpers intended for unit tests.
    static Coefficients canonical_coefficients();
    static Coefficients coefficients_from_parameters(const ParametersG2 &params);
    static Result allocate(const Command &command, const Coefficients &coefficients);
    static bool command_is_finite(const Command &command);
    static bool coefficients_are_finite(const Coefficients &coefficients);
    static float normalise_to_unit(float values[MOTOR_COUNT]);

private:
    const ParametersG2 &_params;
    Result _result;
};
