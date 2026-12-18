// Ручной контур «стик → моторы» в цикле SITL: см. заголовок.

#include "manual_loop.hpp"

#include "blimp_config.h"

#include <algorithm>
#include <cmath>

namespace blimp::sim {
namespace {

// Тяга DShot (0..2047) -> команда физики [0..1]. MotorCommands —
// bidirectional (±1), но политика вывода ядра односторонняя (отрицательная
// тяга смесителя зажата в ноль, см. core/motors/motor_output.hpp), поэтому
// рабочий диапазон команды — [0..1]. 0 (стоп/разарминг) -> 0 тяги.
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

uint16_t stick_to_us(float norm)
{
    constexpr float kUsCenter = 1500.0f;
    const float kUsPerNorm = static_cast<float>(rc::kRcUsMax) - kUsCenter;
    const float us = std::clamp(kUsCenter + kUsPerNorm * norm,
                                static_cast<float>(rc::kRcUsMin),
                                static_cast<float>(rc::kRcUsMax));
    return static_cast<uint16_t>(std::lround(us));
}

rc::RcChannels rc_channels_from_sticks(float roll, float pitch, float forward,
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

void ManualLoop::step(const rc::RcChannels &rc, double dt_s)
{
    if (!(dt_s > 0.0)) {
        return;
    }
    const float dt = static_cast<float>(dt_s);

    // 1. RC-каналы -> ручное задание (конвенция src/main.cpp; тяга — как у
    //    вертолёта: низ стика = 0, вверх = больше).
    setpoint_.position_hold = false;
    setpoint_.manual.roll = rc.norm[kRcChRoll];
    setpoint_.manual.pitch = rc.norm[kRcChPitch];
    setpoint_.manual.forward = (rc.norm[kRcChForward] + 1.0f) / 2.0f;
    setpoint_.manual.yaw = rc.norm[kRcChYaw];

    // 2. Оценка состояния: физика — истина (сенсорные модели — B4).
    const PhysicsState &s = physics_.state();
    estimate_.position_m[0] = static_cast<float>(s.x_m);
    estimate_.position_m[1] = static_cast<float>(s.y_m);
    estimate_.position_m[2] = static_cast<float>(s.z_m);
    estimate_.velocity_mps[0] = static_cast<float>(s.vx_mps);
    estimate_.velocity_mps[1] = static_cast<float>(s.vy_mps);
    estimate_.velocity_mps[2] = static_cast<float>(s.vz_mps);
    estimate_.attitude.roll_rad = 0.0f;  // физика этапа А: только yaw
    estimate_.attitude.pitch_rad = 0.0f;
    estimate_.attitude.yaw_rad = static_cast<float>(s.yaw_rad);
    estimate_.uwb_valid = true;

    // 3. Безопасность: RC инжектируется каждый тик (rc_ok), UWB в ручном
    //    режиме не требуется (как в src/main.cpp). Таймауты/инъекции отказов
    //    — отдельные сценарии (этап 1).
    const bool uwb_ok = estimate_.uwb_valid || !setpoint_.position_hold;
    action_ = failsafe_.update({/*rc_ok=*/true, /*uwb_ok=*/uwb_ok,
                                /*battery_ok=*/true});

    // 4. Управление -> смешивание -> моторы (арминг + failsafe) -> физика.
    axes_ = controller_.update(estimate_, setpoint_, dt);
    float motor_out[mixer::Mixer::kMotors] = {0.0f, 0.0f, 0.0f, 0.0f};
    mixer_.mix(axes_, motor_out);
    motor_output_.update_arming(rc.us[BLIMP_RC_ARM_CH - 1], action_);
    motor_output_.update(motor_out, action_, dt);

    MotorCommands cmd;
    for (size_t i = 0; i < motors::kMotors; ++i) {
        cmd.m[i] = throttle_to_cmd(motor_output_.throttle(i));
    }
    physics_.set_commands(cmd);
    physics_.step(dt_s);
}

}  // namespace blimp::sim
