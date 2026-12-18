#include "MotorMixer.h"

#include <cmath>

namespace {

constexpr float MIX_EPSILON = 1.0e-6f;

float command_axis(const MotorMixer::Command &command, MotorMixer::Axis axis)
{
    switch (axis) {
    case MotorMixer::AXIS_COLLECTIVE:
        return command.collective;
    case MotorMixer::AXIS_VERTICAL:
        return command.vertical;
    case MotorMixer::AXIS_ROLL:
        return command.roll;
    case MotorMixer::AXIS_PITCH:
        return command.pitch;
    case MotorMixer::AXIS_YAW:
        return command.yaw;
    }
    return 0.0f;
}

// Clamp a force-axis request to the interval for which every motor stays
// inside [-1,1] when base[] (the already allocated part) plus
// coefficient * request is applied.  Zero is always feasible because base[]
// is itself bounded, so an interval inverted by roundoff falls back to zero.
float feasible_axis_value(const MotorMixer::Coefficients &coefficients,
                          MotorMixer::Axis axis,
                          const float base[MotorMixer::MOTOR_COUNT],
                          float request)
{
    float minimum = -1.0f;
    float maximum = 1.0f;
    for (uint8_t motor = 0; motor < MotorMixer::MOTOR_COUNT; motor++) {
        const float coefficient = coefficients.motor[motor][axis];
        if (fabsf(coefficient) <= MIX_EPSILON) {
            continue;
        }

        float lower = (-1.0f - base[motor]) / coefficient;
        float upper = (1.0f - base[motor]) / coefficient;
        if (lower > upper) {
            const float temporary = lower;
            lower = upper;
            upper = temporary;
        }
        minimum = MAX(minimum, lower);
        maximum = MIN(maximum, upper);
    }

    if (minimum > maximum) {
        return 0.0f;
    }
    return constrain_float(request, minimum, maximum);
}

} // namespace

MotorMixer::Coefficients MotorMixer::canonical_coefficients()
{
    // Rows are M1 front-left, M2 front-right, M3 rear-left, M4 rear-right
    // (vertical, positive = up), M5 left, M6 right (horizontal, positive =
    // forward).  Columns are forward, up, roll, pitch, yaw.
    Coefficients coefficients {};
    const float canonical[MOTOR_COUNT][AXIS_COUNT] {
        { 0.0f, 1.0f,  1.0f,  1.0f,  0.0f },
        { 0.0f, 1.0f, -1.0f,  1.0f,  0.0f },
        { 0.0f, 1.0f,  1.0f, -1.0f,  0.0f },
        { 0.0f, 1.0f, -1.0f, -1.0f,  0.0f },
        { 1.0f, 0.0f,  0.0f,  0.0f,  1.0f },
        { 1.0f, 0.0f,  0.0f,  0.0f, -1.0f },
    };

    for (uint8_t motor = 0; motor < MOTOR_COUNT; motor++) {
        for (uint8_t axis = 0; axis < AXIS_COUNT; axis++) {
            coefficients.motor[motor][axis] = canonical[motor][axis];
        }
    }
    return coefficients;
}

MotorMixer::Coefficients MotorMixer::coefficients_from_parameters(const ParametersG2 &params)
{
    Coefficients coefficients {};
    for (uint8_t motor = 0; motor < MOTOR_COUNT; motor++) {
        for (uint8_t axis = 0; axis < AXIS_COUNT; axis++) {
            coefficients.motor[motor][axis] =
                params.mixer.coefficient[motor][axis].get();
        }
    }
    return coefficients;
}

bool MotorMixer::command_is_finite(const Command &command)
{
    return std::isfinite(command.collective) &&
           std::isfinite(command.vertical) &&
           std::isfinite(command.roll) &&
           std::isfinite(command.pitch) &&
           std::isfinite(command.yaw);
}

bool MotorMixer::coefficients_are_finite(const Coefficients &coefficients)
{
    for (uint8_t motor = 0; motor < MOTOR_COUNT; motor++) {
        for (uint8_t axis = 0; axis < AXIS_COUNT; axis++) {
            if (!std::isfinite(coefficients.motor[motor][axis])) {
                return false;
            }
        }
    }
    return true;
}

float MotorMixer::normalise_to_unit(float values[MOTOR_COUNT])
{
    float maximum = 0.0f;
    for (uint8_t motor = 0; motor < MOTOR_COUNT; motor++) {
        maximum = MAX(maximum, fabsf(values[motor]));
    }

    if (maximum <= 1.0f) {
        return 1.0f;
    }

    const float scale = 1.0f / maximum;
    for (uint8_t motor = 0; motor < MOTOR_COUNT; motor++) {
        values[motor] *= scale;
    }
    return scale;
}

MotorMixer::Result MotorMixer::allocate(const Command &command,
                                        const Coefficients &coefficients)
{
    Result result {};
    if (!command_is_finite(command) || !coefficients_are_finite(coefficients)) {
        return result;
    }

    const Command bounded {
        constrain_float(command.collective, -1.0f, 1.0f),
        constrain_float(command.vertical, -1.0f, 1.0f),
        constrain_float(command.roll, -1.0f, 1.0f),
        constrain_float(command.pitch, -1.0f, 1.0f),
        constrain_float(command.yaw, -1.0f, 1.0f),
    };

    // Priority: attitude, then vertical force, then forward collective.
    // Build only the attitude part first.  A single scale is applied to all
    // three attitude axes, preserving the requested torque direction.
    float allocated[MOTOR_COUNT] {};
    for (uint8_t motor = 0; motor < MOTOR_COUNT; motor++) {
        for (uint8_t axis = AXIS_ROLL; axis < AXIS_COUNT; axis++) {
            allocated[motor] += coefficients.motor[motor][axis] *
                                command_axis(bounded, static_cast<Axis>(axis));
        }
    }

    result.attitude_scale = normalise_to_unit(allocated);
    result.attitude_limited =
        result.attitude_scale < (1.0f - MIX_EPSILON) ||
        fabsf(bounded.roll - command.roll) > MIX_EPSILON ||
        fabsf(bounded.pitch - command.pitch) > MIX_EPSILON ||
        fabsf(bounded.yaw - command.yaw) > MIX_EPSILON;
    result.achieved_roll = bounded.roll * result.attitude_scale;
    result.achieved_pitch = bounded.pitch * result.attitude_scale;
    result.achieved_yaw = bounded.yaw * result.attitude_scale;

    // Vertical force uses whatever headroom attitude left on its motors.
    result.achieved_vertical = feasible_axis_value(
        coefficients, AXIS_VERTICAL, allocated, bounded.vertical);
    result.vertical_limited =
        fabsf(result.achieved_vertical - command.vertical) > MIX_EPSILON;
    for (uint8_t motor = 0; motor < MOTOR_COUNT; motor++) {
        allocated[motor] += coefficients.motor[motor][AXIS_VERTICAL] *
                            result.achieved_vertical;
    }

    // Forward collective gets the remaining headroom.  This also supports a
    // user-supplied FWD column whose entries are not all +1.
    result.achieved_collective = feasible_axis_value(
        coefficients, AXIS_COLLECTIVE, allocated, bounded.collective);
    result.collective_limited =
        fabsf(result.achieved_collective - command.collective) > MIX_EPSILON;

    for (uint8_t motor = 0; motor < MOTOR_COUNT; motor++) {
        const float output = allocated[motor] +
            coefficients.motor[motor][AXIS_COLLECTIVE] * result.achieved_collective;
        result.motor[motor] = constrain_float(output, -1.0f, 1.0f);
    }

    result.valid = true;
    return result;
}

const MotorMixer::Result &MotorMixer::allocate(const Command &command)
{
    _result = allocate(command, coefficients_from_parameters(_params));
    return _result;
}

void MotorMixer::reset()
{
    _result = Result {};
}

float MotorMixer::output(uint8_t motor_index) const
{
    if (motor_index >= MOTOR_COUNT) {
        return 0.0f;
    }
    return _result.motor[motor_index];
}
