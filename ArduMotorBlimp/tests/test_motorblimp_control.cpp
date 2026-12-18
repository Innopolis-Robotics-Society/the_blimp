#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>

#include <cmath>
#include <limits>

#include "FlightControl.h"
#include "MotorMixer.h"
#include "defines.h"

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// The production parameter table lives in Parameters.cpp, which also owns the
// complete vehicle object graph and is intentionally not linked into this
// focused controller test.  Tests set every controller parameter explicitly;
// an empty table only satisfies ParametersG2's normal default-initialisation
// constructor without pulling the whole vehicle into this binary.
const AP_Param::GroupInfo ParametersG2::var_info[] = {
    AP_GROUPEND
};
const AP_Param::GroupInfo MixerParams::var_info[] = {
    AP_GROUPEND
};

namespace {

constexpr float EPSILON = 1.0e-5f;

Quaternion attitude_from_euler(float roll_rad, float pitch_rad, float yaw_rad)
{
    Quaternion attitude;
    attitude.from_euler(roll_rad, pitch_rad, yaw_rad);
    attitude.normalize();
    return attitude;
}

void expect_vector_near(const Vector3f &actual,
                        const Vector3f &expected,
                        float tolerance = EPSILON)
{
    EXPECT_NEAR(actual.x, expected.x, tolerance);
    EXPECT_NEAR(actual.y, expected.y, tolerance);
    EXPECT_NEAR(actual.z, expected.z, tolerance);
}

// Motor order: M1 front-left, M2 front-right, M3 rear-left, M4 rear-right
// (vertical), M5 left, M6 right (horizontal).
void expect_motor_outputs(const MotorMixer::Result &result,
                          float m1,
                          float m2,
                          float m3,
                          float m4,
                          float m5,
                          float m6,
                          float tolerance = EPSILON)
{
    EXPECT_NEAR(result.motor[0], m1, tolerance);
    EXPECT_NEAR(result.motor[1], m2, tolerance);
    EXPECT_NEAR(result.motor[2], m3, tolerance);
    EXPECT_NEAR(result.motor[3], m4, tolerance);
    EXPECT_NEAR(result.motor[4], m5, tolerance);
    EXPECT_NEAR(result.motor[5], m6, tolerance);
}

MotorMixer::Command mixer_command(float collective,
                                  float vertical,
                                  float roll,
                                  float pitch,
                                  float yaw)
{
    MotorMixer::Command command;
    command.collective = collective;
    command.vertical = vertical;
    command.roll = roll;
    command.pitch = pitch;
    command.yaw = yaw;
    return command;
}

void configure_controller_parameters(ParametersG2 &params)
{
    params.att_angle_roll_p.set(2.5f);
    params.att_angle_pitch_p.set(2.5f);
    params.att_angle_yaw_p.set(2.0f);
    params.att_rate_roll_max_dps.set(60.0f);
    params.att_rate_pitch_max_dps.set(60.0f);
    params.att_rate_yaw_max_dps.set(45.0f);

    params.manual_roll_max_deg.set(30.0f);
    params.manual_yaw_rate_max_dps.set(60.0f);
    params.manual_collective_max.set(0.8f);
    params.manual_vertical_max.set(0.6f);

    params.position_p.set(1.0f);
    params.velocity_p.set(1.0f);
    params.velocity_i.set(0.0f);
    params.velocity_imax.set(0.5f);
    params.nav_velocity_max_mps.set(10.0f);
    params.nav_accel_max_mss.set(1.0f);
    params.nav_collective_max.set(0.8f);
    params.nav_vertical_max.set(0.5f);
    params.nav_accel_min_mss.set(0.001f);
    params.nav_reverse_hysteresis.set(0.2f);
    params.nav_thrust_angle_deg.set(30.0f);
    params.waypoint_radius_m.set(0.2f);
    params.waypoint_speed_mps.set(0.1f);
}

FlightControl::NavigationState navigation_state(
    const Vector3f &position_ned_m = Vector3f {},
    const Vector3f &velocity_ned_mps = Vector3f {},
    const Quaternion &attitude_body_to_ned = attitude_from_euler(0.0f, 0.0f, 0.0f))
{
    FlightControl::NavigationState state;
    state.position_ned_m = position_ned_m;
    state.velocity_ned_mps = velocity_ned_mps;
    state.attitude_body_to_ned = attitude_body_to_ned;
    state.position_valid = true;
    state.velocity_valid = true;
    state.attitude_valid = true;
    return state;
}

} // namespace

static_assert(!mode_requires_compass(Mode::MANUAL),
              "MANUAL must allow gyro-only yaw control");
static_assert(mode_requires_compass(Mode::HOLD),
              "HOLD must retain an absolute heading source");
static_assert(mode_requires_compass(Mode::AUTO),
              "AUTO must retain an absolute heading source");
static_assert(mode_requires_compass(Mode::GUIDED),
              "GUIDED must retain an absolute heading source");

TEST(MotorMixer, CanonicalAxisSigns)
{
    const MotorMixer::Coefficients coefficients =
        MotorMixer::canonical_coefficients();

    // Forward collective drives only the horizontal pair.
    MotorMixer::Result result = MotorMixer::allocate(
        mixer_command(0.2f, 0.0f, 0.0f, 0.0f, 0.0f), coefficients);
    ASSERT_TRUE(result.valid);
    expect_motor_outputs(result, 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 0.2f);

    // Vertical force drives only the four vertical motors.
    result = MotorMixer::allocate(
        mixer_command(0.0f, 0.2f, 0.0f, 0.0f, 0.0f), coefficients);
    ASSERT_TRUE(result.valid);
    expect_motor_outputs(result, 0.2f, 0.2f, 0.2f, 0.2f, 0.0f, 0.0f);

    // Positive roll lowers the right side: left motors push up.
    result = MotorMixer::allocate(
        mixer_command(0.0f, 0.0f, 0.2f, 0.0f, 0.0f), coefficients);
    ASSERT_TRUE(result.valid);
    expect_motor_outputs(result, 0.2f, -0.2f, 0.2f, -0.2f, 0.0f, 0.0f);

    // Positive pitch raises the nose: front motors push up.
    result = MotorMixer::allocate(
        mixer_command(0.0f, 0.0f, 0.0f, 0.2f, 0.0f), coefficients);
    ASSERT_TRUE(result.valid);
    expect_motor_outputs(result, 0.2f, 0.2f, -0.2f, -0.2f, 0.0f, 0.0f);

    // Positive yaw turns the nose right: the left motor pushes forward.
    result = MotorMixer::allocate(
        mixer_command(0.0f, 0.0f, 0.0f, 0.0f, 0.2f), coefficients);
    ASSERT_TRUE(result.valid);
    expect_motor_outputs(result, 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, -0.2f);
}

TEST(MotorMixer, AttitudeHasPriorityOverVerticalForce)
{
    // Roll and pitch together saturate the diagonal M1/M4 pair.
    const MotorMixer::Result result = MotorMixer::allocate(
        mixer_command(0.8f, 0.5f, 0.8f, 0.8f, 0.0f),
        MotorMixer::canonical_coefficients());

    ASSERT_TRUE(result.valid);
    EXPECT_TRUE(result.attitude_limited);
    EXPECT_NEAR(result.attitude_scale, 0.625f, EPSILON);
    EXPECT_NEAR(result.achieved_roll, 0.5f, EPSILON);
    EXPECT_NEAR(result.achieved_pitch, 0.5f, EPSILON);

    // No vertical headroom is left on M1/M4, so lift is withheld rather than
    // clipping one motor and corrupting the torque.
    EXPECT_TRUE(result.vertical_limited);
    EXPECT_NEAR(result.achieved_vertical, 0.0f, EPSILON);

    // The horizontal pair is independent and keeps the full collective.
    EXPECT_FALSE(result.collective_limited);
    EXPECT_NEAR(result.achieved_collective, 0.8f, EPSILON);
    expect_motor_outputs(result, 1.0f, 0.0f, 0.0f, -1.0f, 0.8f, 0.8f);
}

TEST(MotorMixer, VerticalUsesRemainingHeadroom)
{
    const MotorMixer::Result result = MotorMixer::allocate(
        mixer_command(0.0f, 0.8f, 0.5f, 0.0f, 0.0f),
        MotorMixer::canonical_coefficients());

    ASSERT_TRUE(result.valid);
    EXPECT_FALSE(result.attitude_limited);
    EXPECT_TRUE(result.vertical_limited);
    EXPECT_NEAR(result.achieved_vertical, 0.5f, EPSILON);
    expect_motor_outputs(result, 1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
}

TEST(MotorMixer, YawHasPriorityOverForwardCollective)
{
    const MotorMixer::Result result = MotorMixer::allocate(
        mixer_command(0.8f, 0.0f, 0.0f, 0.0f, 0.8f),
        MotorMixer::canonical_coefficients());

    ASSERT_TRUE(result.valid);
    EXPECT_FALSE(result.attitude_limited);
    EXPECT_NEAR(result.achieved_yaw, 0.8f, EPSILON);
    EXPECT_TRUE(result.collective_limited);
    EXPECT_NEAR(result.achieved_collective, 0.2f, EPSILON);
    expect_motor_outputs(result, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, -0.6f);
}

TEST(MotorMixer, AllocationStaysBoundedAndReconstructable)
{
    const MotorMixer::Coefficients coefficients =
        MotorMixer::canonical_coefficients();
    const float requests[] {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f};

    for (const float collective : requests) {
        for (const float vertical : requests) {
            for (const float roll : requests) {
                for (const float pitch : requests) {
                    for (const float yaw : requests) {
                        const MotorMixer::Result result = MotorMixer::allocate(
                            mixer_command(collective, vertical, roll, pitch, yaw),
                            coefficients);
                        ASSERT_TRUE(result.valid);

                        for (uint8_t motor = 0;
                             motor < MotorMixer::MOTOR_COUNT;
                             motor++) {
                            EXPECT_GE(result.motor[motor], -1.0f - EPSILON);
                            EXPECT_LE(result.motor[motor], 1.0f + EPSILON);

                            const float *row = coefficients.motor[motor];
                            const float reconstructed =
                                row[MotorMixer::AXIS_COLLECTIVE] *
                                    result.achieved_collective +
                                row[MotorMixer::AXIS_VERTICAL] *
                                    result.achieved_vertical +
                                row[MotorMixer::AXIS_ROLL] *
                                    result.achieved_roll +
                                row[MotorMixer::AXIS_PITCH] *
                                    result.achieved_pitch +
                                row[MotorMixer::AXIS_YAW] *
                                    result.achieved_yaw;
                            EXPECT_NEAR(result.motor[motor], reconstructed, EPSILON);
                        }
                    }
                }
            }
        }
    }
}

TEST(MotorMixer, RejectsNonFiniteInputsWithoutMotorOutput)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float infinity = std::numeric_limits<float>::infinity();
    MotorMixer::Coefficients coefficients =
        MotorMixer::canonical_coefficients();

    MotorMixer::Command command;
    command.collective = nan;
    MotorMixer::Result result = MotorMixer::allocate(command, coefficients);
    EXPECT_FALSE(result.valid);
    expect_motor_outputs(result, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    command = MotorMixer::Command {};
    command.vertical = nan;
    result = MotorMixer::allocate(command, coefficients);
    EXPECT_FALSE(result.valid);
    expect_motor_outputs(result, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    command = MotorMixer::Command {};
    command.yaw = infinity;
    result = MotorMixer::allocate(command, coefficients);
    EXPECT_FALSE(result.valid);
    expect_motor_outputs(result, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    command = MotorMixer::Command {};
    coefficients.motor[2][MotorMixer::AXIS_PITCH] = nan;
    result = MotorMixer::allocate(command, coefficients);
    EXPECT_FALSE(result.valid);
    expect_motor_outputs(result, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

TEST(FlightControl, QuaternionErrorUsesBodyAxesAndShortestRotation)
{
    const Quaternion identity = attitude_from_euler(0.0f, 0.0f, 0.0f);
    const Quaternion roll_target =
        attitude_from_euler(radians(20.0f), 0.0f, 0.0f);
    expect_vector_near(
        FlightControl::quaternion_error_body(identity, roll_target),
        Vector3f {radians(20.0f), 0.0f, 0.0f});

    const Quaternion current =
        attitude_from_euler(0.0f, 0.0f, radians(170.0f));
    Quaternion target =
        attitude_from_euler(0.0f, 0.0f, radians(-170.0f));
    Vector3f error = FlightControl::quaternion_error_body(current, target);
    EXPECT_NEAR(error.x, 0.0f, EPSILON);
    EXPECT_NEAR(error.y, 0.0f, EPSILON);
    EXPECT_NEAR(error.z, radians(20.0f), EPSILON);

    // q and -q must lead to the same attitude error.
    target.q1 = -target.q1;
    target.q2 = -target.q2;
    target.q3 = -target.q3;
    target.q4 = -target.q4;
    expect_vector_near(
        FlightControl::quaternion_error_body(current, target), error);
}

TEST(FlightControl, ManualYawStickCommandsBodyRateWithoutHeadingHold)
{
    // ParametersG2 is a static vehicle object in production.  Keep the same
    // zero-initialisation guarantee here for its embedded AC_PID objects.
    static ParametersG2 params;
    configure_controller_parameters(params);
    FlightControl controller(params);

    const Quaternion initial =
        attitude_from_euler(0.0f, 0.0f, radians(40.0f));
    controller.reset(initial);

    FlightControl::AttitudeTarget target;
    FlightControl::ManualInput input;
    input.yaw = 0.5f;
    ASSERT_TRUE(controller.build_manual_target(input, initial, 0.02f, target));
    EXPECT_TRUE(target.use_yaw_rate);
    EXPECT_NEAR(target.yaw_rate_target_rads, radians(30.0f), EPSILON);
    EXPECT_NEAR(target.attitude_body_to_ned.get_euler_yaw(),
                radians(40.0f), EPSILON);

    FlightControl::AttitudeControlOutput control = controller.update_attitude(
        target, initial, Vector3f {}, 0.02f);
    ASSERT_TRUE(control.valid);
    EXPECT_NEAR(control.rate_target_rads.z, radians(30.0f), EPSILON);

    // The same stick position commands the same body rate after the estimated
    // heading changes.  MANUAL follows the current yaw for its roll/pitch
    // attitude target instead of retaining an absolute compass heading.
    const Quaternion disturbed =
        attitude_from_euler(0.0f, 0.0f, radians(-70.0f));
    ASSERT_TRUE(controller.build_manual_target(input, disturbed, 0.1f, target));
    EXPECT_TRUE(target.use_yaw_rate);
    EXPECT_NEAR(target.yaw_rate_target_rads, radians(30.0f), EPSILON);
    EXPECT_NEAR(target.attitude_body_to_ned.get_euler_yaw(),
                radians(-70.0f), EPSILON);

    control = controller.update_attitude(target, disturbed, Vector3f {}, 0.1f);
    ASSERT_TRUE(control.valid);
    EXPECT_NEAR(control.rate_target_rads.z, radians(30.0f), EPSILON);

    input.roll = 0.5f;
    input.vertical = -0.5f;
    input.yaw = 0.0f;
    input.collective = -0.5f;
    ASSERT_TRUE(controller.build_manual_target(input, disturbed, 0.1f, target));
    EXPECT_TRUE(target.use_yaw_rate);
    EXPECT_NEAR(target.yaw_rate_target_rads, 0.0f, EPSILON);
    EXPECT_NEAR(target.attitude_body_to_ned.get_euler_roll(),
                radians(15.0f), EPSILON);
    EXPECT_NEAR(target.attitude_body_to_ned.get_euler_pitch(), 0.0f, EPSILON);
    EXPECT_NEAR(target.attitude_body_to_ned.get_euler_yaw(),
                radians(-70.0f), EPSILON);
    EXPECT_NEAR(target.collective, -0.4f, EPSILON);
    EXPECT_NEAR(target.vertical, -0.3f, EPSILON);

    control = controller.update_attitude(target, disturbed, Vector3f {}, 0.1f);
    ASSERT_TRUE(control.valid);
    EXPECT_NEAR(control.rate_target_rads.z, 0.0f, EPSILON);
}

TEST(FlightControl, ManualRollPitchControlIsIndependentOfDriftingYaw)
{
    static ParametersG2 params;
    configure_controller_parameters(params);
    FlightControl controller(params);

    const Quaternion first_attitude = attitude_from_euler(
        radians(5.0f), radians(-10.0f), radians(40.0f));
    const Quaternion second_attitude = attitude_from_euler(
        radians(5.0f), radians(-10.0f), radians(-70.0f));
    const FlightControl::ManualInput input {
        0.2f, // collective
        0.3f, // vertical
        0.5f, // roll
        0.5f  // yaw
    };

    FlightControl::AttitudeTarget first_target;
    ASSERT_TRUE(controller.build_manual_target(
        input, first_attitude, 0.02f, first_target));
    const FlightControl::AttitudeControlOutput first_control =
        controller.update_attitude(
            first_target, first_attitude, Vector3f {}, 0.02f);
    ASSERT_TRUE(first_control.valid);

    FlightControl::AttitudeTarget second_target;
    ASSERT_TRUE(controller.build_manual_target(
        input, second_attitude, 0.02f, second_target));
    const FlightControl::AttitudeControlOutput second_control =
        controller.update_attitude(
            second_target, second_attitude, Vector3f {}, 0.02f);
    ASSERT_TRUE(second_control.valid);

    EXPECT_NEAR(first_control.attitude_error_rad.x,
                second_control.attitude_error_rad.x, EPSILON);
    EXPECT_NEAR(first_control.attitude_error_rad.y,
                second_control.attitude_error_rad.y, EPSILON);
    EXPECT_NEAR(first_control.rate_target_rads.x,
                second_control.rate_target_rads.x, EPSILON);
    EXPECT_NEAR(first_control.rate_target_rads.y,
                second_control.rate_target_rads.y, EPSILON);
    EXPECT_NEAR(first_control.rate_target_rads.z,
                radians(30.0f), EPSILON);
    EXPECT_NEAR(second_control.rate_target_rads.z,
                radians(30.0f), EPSILON);
}

TEST(FlightControl, ManualRejectsInvalidInputAndTimeStep)
{
    ParametersG2 params;
    configure_controller_parameters(params);
    FlightControl controller(params);
    const Quaternion identity = attitude_from_euler(0.0f, 0.0f, 0.0f);
    controller.reset(identity);

    FlightControl::AttitudeTarget target;
    FlightControl::ManualInput input;
    EXPECT_FALSE(controller.build_manual_target(input, identity, 0.0f, target));

    input.vertical = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(controller.build_manual_target(input, identity, 0.02f, target));
}

TEST(FlightControl, ManualHoldsPitchLevelAndPassesVerticalThrust)
{
    static ParametersG2 params;
    configure_controller_parameters(params);
    FlightControl controller(params);

    // Nose 12 degrees down: the target is still level, so the pitch loop
    // requests nose-up rate while the stick commands lift directly.
    const Quaternion nose_down =
        attitude_from_euler(0.0f, radians(-12.0f), radians(25.0f));
    controller.reset(nose_down);

    FlightControl::ManualInput input;
    input.vertical = 1.0f;
    FlightControl::AttitudeTarget target;
    ASSERT_TRUE(controller.build_manual_target(input, nose_down, 0.02f, target));
    EXPECT_NEAR(target.attitude_body_to_ned.get_euler_pitch(), 0.0f, EPSILON);
    EXPECT_NEAR(target.attitude_body_to_ned.get_euler_roll(), 0.0f, EPSILON);
    EXPECT_NEAR(target.vertical, 0.6f, EPSILON);
    EXPECT_NEAR(target.collective, 0.0f, EPSILON);

    const FlightControl::AttitudeControlOutput control =
        controller.update_attitude(target, nose_down, Vector3f {}, 0.02f);
    ASSERT_TRUE(control.valid);
    EXPECT_GT(control.rate_target_rads.y, 0.0f);
    EXPECT_NEAR(control.vertical, 0.6f, EPSILON);

    // Stick below centre is a signed descent request.
    input.vertical = -0.5f;
    ASSERT_TRUE(controller.build_manual_target(input, nose_down, 0.02f, target));
    EXPECT_NEAR(target.vertical, -0.3f, EPSILON);
}

TEST(FlightControl, GuidanceTurnsLevelHeadingTowardHorizontalDemand)
{
    ParametersG2 params;
    configure_controller_parameters(params);

    const Quaternion identity = attitude_from_euler(0.0f, 0.0f, 0.0f);
    FlightControl controller(params);
    controller.reset(identity);
    ASSERT_TRUE(controller.set_position_target(Vector3f {0.0f, 10.0f, 0.0f}));

    FlightControl::GuidanceOutput output =
        controller.update_guidance(navigation_state(), 0.02f);
    ASSERT_TRUE(output.valid);
    EXPECT_EQ(output.thrust_sign, 1);
    expect_vector_near(output.axis_target_ned, Vector3f {0.0f, 1.0f, 0.0f});
    EXPECT_NEAR(output.attitude.attitude_body_to_ned.get_euler_yaw(),
                radians(90.0f), EPSILON);
    EXPECT_NEAR(output.attitude.attitude_body_to_ned.get_euler_roll(), 0.0f, EPSILON);
    EXPECT_NEAR(output.attitude.attitude_body_to_ned.get_euler_pitch(), 0.0f, EPSILON);
    // At a 90-degree heading error thrust is withheld while the nose turns.
    EXPECT_NEAR(output.attitude.collective, 0.0f, EPSILON);
    EXPECT_NEAR(output.attitude.vertical, 0.0f, EPSILON);

    const Quaternion pointing_east =
        attitude_from_euler(0.0f, 0.0f, radians(90.0f));
    FlightControl aligned_controller(params);
    aligned_controller.reset(pointing_east);
    ASSERT_TRUE(aligned_controller.set_position_target(
        Vector3f {0.0f, 10.0f, 0.0f}));
    output = aligned_controller.update_guidance(
        navigation_state(Vector3f {}, Vector3f {}, pointing_east), 0.02f);
    ASSERT_TRUE(output.valid);
    expect_vector_near(output.axis_target_ned, Vector3f {0.0f, 1.0f, 0.0f});
    EXPECT_GT(output.attitude.collective, 0.0f);
}

TEST(FlightControl, GuidanceClimbsAndDescendsLevelWithVerticalThrust)
{
    ParametersG2 params;
    configure_controller_parameters(params);
    FlightControl controller(params);
    const Quaternion heading_40 =
        attitude_from_euler(0.0f, 0.0f, radians(40.0f));
    controller.reset(heading_40);

    // Negative NED Z is upward.  The vertical motors provide the climb: the
    // hull stays level on its current heading and no forward thrust is used.
    ASSERT_TRUE(controller.set_position_target(Vector3f {0.0f, 0.0f, -10.0f}));
    FlightControl::GuidanceOutput output = controller.update_guidance(
        navigation_state(Vector3f {}, Vector3f {}, heading_40), 0.02f);

    ASSERT_TRUE(output.valid);
    EXPECT_NEAR(output.attitude.attitude_body_to_ned.get_euler_pitch(), 0.0f, EPSILON);
    EXPECT_NEAR(output.attitude.attitude_body_to_ned.get_euler_roll(), 0.0f, EPSILON);
    EXPECT_NEAR(output.attitude.attitude_body_to_ned.get_euler_yaw(),
                radians(40.0f), EPSILON);
    EXPECT_NEAR(output.attitude.collective, 0.0f, EPSILON);
    // The request saturates at NAV_ACC_MAX, i.e. full NAV_UP_MAX.
    EXPECT_NEAR(output.attitude.vertical, 0.5f, EPSILON);

    ASSERT_TRUE(controller.set_position_target(Vector3f {0.0f, 0.0f, 10.0f}));
    output = controller.update_guidance(
        navigation_state(Vector3f {}, Vector3f {}, heading_40), 0.02f);
    ASSERT_TRUE(output.valid);
    EXPECT_NEAR(output.attitude.vertical, -0.5f, EPSILON);
}

TEST(FlightControl, ReverseSelectionUsesHysteresis)
{
    ParametersG2 params;
    configure_controller_parameters(params);
    FlightControl controller(params);
    const Quaternion identity = attitude_from_euler(0.0f, 0.0f, 0.0f);
    controller.reset(identity);
    const FlightControl::NavigationState state = navigation_state();

    ASSERT_TRUE(controller.set_position_target(Vector3f {-10.0f, 0.0f, 0.0f}));
    FlightControl::GuidanceOutput output =
        controller.update_guidance(state, 0.02f);
    ASSERT_TRUE(output.valid);
    EXPECT_EQ(output.thrust_sign, -1);
    EXPECT_LT(output.attitude.collective, 0.0f);
    // Reverse thrust lets the vehicle keep its nose pointed along +X.
    expect_vector_near(output.axis_target_ned, Vector3f {1.0f, 0.0f, 0.0f});

    // A nearly sideways request with only a small +X component is inside the
    // hysteresis band and must not cause a forward/reverse chatter event.
    ASSERT_TRUE(controller.set_position_target(Vector3f {0.1f, 10.0f, 0.0f}));
    output = controller.update_guidance(state, 0.02f);
    ASSERT_TRUE(output.valid);
    EXPECT_EQ(output.thrust_sign, -1);

    // A decisive request in front crosses the hysteresis threshold.
    ASSERT_TRUE(controller.set_position_target(Vector3f {10.0f, 0.0f, 0.0f}));
    output = controller.update_guidance(state, 0.02f);
    ASSERT_TRUE(output.valid);
    EXPECT_EQ(output.thrust_sign, 1);
    EXPECT_GT(output.attitude.collective, 0.0f);
}

TEST(FlightControl, WaypointRequiresBothPositionAndSpeedTolerance)
{
    ParametersG2 params;
    configure_controller_parameters(params);
    FlightControl controller(params);
    controller.reset(attitude_from_euler(0.0f, 0.0f, 0.0f));
    ASSERT_TRUE(controller.set_position_target(Vector3f {}));

    FlightControl::GuidanceOutput output = controller.update_guidance(
        navigation_state(Vector3f {0.1f, 0.0f, 0.0f},
                         Vector3f {0.05f, 0.0f, 0.0f}),
        0.02f);
    ASSERT_TRUE(output.valid);
    EXPECT_TRUE(output.waypoint_reached);

    output = controller.update_guidance(
        navigation_state(Vector3f {0.1f, 0.0f, 0.0f},
                         Vector3f {0.11f, 0.0f, 0.0f}),
        0.02f);
    ASSERT_TRUE(output.valid);
    EXPECT_FALSE(output.waypoint_reached);

    output = controller.update_guidance(
        navigation_state(Vector3f {0.21f, 0.0f, 0.0f}, Vector3f {}),
        0.02f);
    ASSERT_TRUE(output.valid);
    EXPECT_FALSE(output.waypoint_reached);
}

TEST(FlightControl, InvalidNavigationDataIsRejectedSafely)
{
    ParametersG2 params;
    configure_controller_parameters(params);
    FlightControl controller(params);
    controller.reset(attitude_from_euler(0.0f, 0.0f, 0.0f));
    ASSERT_TRUE(controller.set_position_target(Vector3f {1.0f, 0.0f, 0.0f}));

    const Vector3f original_target = controller.position_target();
    EXPECT_FALSE(controller.set_position_target(Vector3f {
        std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f}));
    expect_vector_near(controller.position_target(), original_target);

    FlightControl::NavigationState state = navigation_state();
    state.position_valid = false;
    const FlightControl::GuidanceOutput output =
        controller.update_guidance(state, 0.02f);
    EXPECT_FALSE(output.valid);
    EXPECT_FALSE(output.attitude.valid);
    EXPECT_NEAR(output.attitude.collective, 0.0f, EPSILON);
    EXPECT_NEAR(output.attitude.vertical, 0.0f, EPSILON);
}

AP_GTEST_MAIN()
