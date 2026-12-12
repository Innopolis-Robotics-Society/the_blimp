// Сценарный контур сима: см. заголовок.

#include "scenario_loop.hpp"

#include "blimp_config.h"

#include <algorithm>
#include <cmath>

namespace blimp::sim::scenario {
namespace {

// Нормализованная ось [-1..1] -> ширина импульса, мкс (масштаб rc/crsf.hpp).
uint16_t stick_to_us(float norm)
{
    constexpr float kUsCenter = 1500.0f;
    const float kUsPerNorm = static_cast<float>(rc::kRcUsMax) - kUsCenter;
    const float us = std::clamp(kUsCenter + kUsPerNorm * norm,
                                static_cast<float>(rc::kRcUsMin),
                                static_cast<float>(rc::kRcUsMax));
    return static_cast<uint16_t>(std::lround(us));
}

// Тяга DShot (0..2047) -> команда физики [0..1] (политика вывода ядра
// односторонняя: отрицательная тяга смесителя зажата в ноль).
float throttle_to_cmd(uint16_t throttle)
{
    if (throttle <= motors::kThrottleMin) {
        return 0.0f;
    }
    const float span = static_cast<float>(motors::kThrottleMax - motors::kThrottleMin);
    const float x = (static_cast<float>(throttle) -
                     static_cast<float>(motors::kThrottleMin)) / span;
    return std::clamp(x, 0.0f, 1.0f);
}

}  // namespace

rc::RcChannels channels_from_sticks(float roll, float pitch, float forward,
                                    float yaw, uint16_t arm_switch_us)
{
    rc::RcChannels rc = {};
    for (size_t i = 0; i < rc::RcChannels::kCount; ++i) {
        rc.us[i] = stick_to_us(0.0f);
        rc.norm[i] = 0.0f;
    }
    const float sticks[kRcChYaw + 1] = {roll, pitch, forward, yaw};
    for (size_t i = 0; i <= kRcChYaw; ++i) {
        rc.norm[i] = sticks[i];
        rc.us[i] = stick_to_us(sticks[i]);
    }
    // Арминг — канал BLIMP_RC_ARM_CH (в конфиге нумерация с единицы).
    rc.us[BLIMP_RC_ARM_CH - 1] = arm_switch_us;
    rc.norm[BLIMP_RC_ARM_CH - 1] =
        (static_cast<float>(arm_switch_us) - 1500.0f) / 512.0f;
    return rc;
}

void Vehicle::step(const ScenarioInput &in, double dt_s)
{
    if (!(dt_s > 0.0)) {
        return;
    }
    const float dt = static_cast<float>(dt_s);

    // 1. Задание: position hold (setpoint миссии/удержания) либо ручное из
    //    каналов пульта (конвенция src/main.cpp; тяга — как у вертолёта:
    //    низ стика = 0, вверх = больше).
    control::Setpoint setpoint;
    setpoint.position_hold = in.position_hold;
    for (size_t i = 0; i < 3; ++i) {
        setpoint.target_m[i] = in.target_m[i];
    }
    setpoint.manual.roll = in.rc.norm[kRcChRoll];
    setpoint.manual.pitch = in.rc.norm[kRcChPitch];
    setpoint.manual.forward = (in.rc.norm[kRcChForward] + 1.0f) / 2.0f;
    setpoint.manual.yaw = in.rc.norm[kRcChYaw];

    // 2. Оценка состояния: физика — истина (сенсорные модели не подключены,
    //    см. комментарий в заголовке).
    const PhysicsState &s = physics_.state();
    estimate_.position_m[0] = static_cast<float>(s.x_m);
    estimate_.position_m[1] = static_cast<float>(s.y_m);
    estimate_.position_m[2] = static_cast<float>(s.z_m);
    estimate_.velocity_mps[0] = static_cast<float>(s.vx_mps);
    estimate_.velocity_mps[1] = static_cast<float>(s.vy_mps);
    estimate_.velocity_mps[2] = static_cast<float>(s.vz_mps);
    estimate_.attitude.roll_rad = static_cast<float>(s.roll_rad);
    estimate_.attitude.pitch_rad = static_cast<float>(s.pitch_rad);
    estimate_.attitude.yaw_rad = static_cast<float>(s.yaw_rad);
    estimate_.uwb_valid = in.uwb_ok;

    // 3. Безопасность: полный набор входов монитора — инъекции отказов и
    //    ролей в руках сценария (см. таблицу политики core/failsafe).
    action_ = failsafe_.update({.rc_ok = in.rc_ok,
                                .uwb_ok = in.uwb_ok,
                                .battery_ok = in.battery_ok,
                                .radio_ok = in.radio_ok,
                                .heartbeat_ok = in.heartbeat_ok,
                                .model_match = in.model_match});

    // 4. Управление -> смешивание -> моторы (арминг + failsafe) -> физика.
    axes_ = controller_.update(estimate_, setpoint, dt);
    float motor_out[mixer::Mixer::kMotors] = {0.0f, 0.0f, 0.0f, 0.0f};
    mixer_.mix(axes_, motor_out);
    motor_output_.update_arming(in.rc.us[BLIMP_RC_ARM_CH - 1], action_);
    motor_output_.update(motor_out, action_, dt);

    MotorCommands cmd;
    for (size_t i = 0; i < motors::kMotors; ++i) {
        cmd.m[i] = throttle_to_cmd(motor_output_.throttle(i));
    }
    physics_.set_commands(cmd);
    physics_.step(dt_s);
}

}  // namespace blimp::sim::scenario
