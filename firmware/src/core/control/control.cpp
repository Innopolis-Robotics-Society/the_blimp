#include "core/control/control.hpp"

#include "core/mavlink/params.hpp"

namespace blimp::control {
namespace {

float clamp(float v, float limit)
{
    if (v > limit) {
        return limit;
    }
    if (v < -limit) {
        return -limit;
    }
    return v;
}

// Мёртвая зона: внутри — ноль, снаружи — срезаем порог (непрерывно).
float apply_deadband(float v, float deadband)
{
    if (v > deadband) {
        return v - deadband;
    }
    if (v < -deadband) {
        return v + deadband;
    }
    return 0.0f;
}

// Приводим угол к (-pi, pi] — для ошибки курса.
float wrap_pi(float a)
{
    constexpr float kPi = 3.14159265358979f;
    constexpr float kTwoPi = 2.0f * kPi;
    while (a > kPi) {
        a -= kTwoPi;
    }
    while (a < -kPi) {
        a += kTwoPi;
    }
    return a;
}

}  // namespace

void Pid::reset()
{
    integrator_ = 0.0f;
    prev_error_ = 0.0f;
    has_prev_ = false;
}

float Pid::update(const PidGains &gains, float error, float dt_s)
{
    const float p = gains.kp * error;

    float d = 0.0f;
    if (has_prev_ && dt_s > 0.0f) {
        d = gains.kd * (error - prev_error_) / dt_s;
    }
    prev_error_ = error;
    has_prev_ = true;

    // Кандидат интегратора (в единицах выхода), зажат ±i_limit.
    float i_new = integrator_;
    if (gains.ki != 0.0f && dt_s > 0.0f) {
        i_new = clamp(integrator_ + gains.ki * error * dt_s, gains.i_limit);
    }

    const float raw = p + i_new + d;

    // Анти-windup (conditional integration): не копим интегратор, если выход
    // уже насыщен в сторону ошибки.
    const bool saturated_high = (raw >= gains.out_limit) && (error > 0.0f);
    const bool saturated_low = (raw <= -gains.out_limit) && (error < 0.0f);
    if (!saturated_high && !saturated_low) {
        integrator_ = i_new;
    }

    return clamp(raw, gains.out_limit);
}

mixer::Axes Controller::update(const estimator::State &state, const Setpoint &sp, float dt_s)
{
    if (!sp.position_hold) {
        // Ручной режим — passthrough; PID-состояние сбрасываем, чтобы при
        // повторном входе в position_hold не достался старый интегратор.
        roll_pid_.reset();
        pitch_pid_.reset();
        yaw_pid_.reset();
        heading_captured_ = false;
        return sp.manual;
    }

    if (!heading_captured_) {
        // Держим курс, на котором зашли в position_hold.
        yaw_target_rad_ = state.attitude.yaw_rad;
        heading_captured_ = true;
    }

    // 1) Позиция → целевая скорость.
    const float pos_err[3] = {
        apply_deadband(sp.target_m[0] - state.position_m[0], params_.pos_deadband_m),
        apply_deadband(sp.target_m[1] - state.position_m[1], params_.pos_deadband_m),
        apply_deadband(sp.target_m[2] - state.position_m[2], params_.pos_deadband_m),
    };
    const float vel_target[3] = {
        clamp(params_.kp_pos * pos_err[0], params_.vel_limit_xy_mps),
        clamp(params_.kp_pos * pos_err[1], params_.vel_limit_xy_mps),
        clamp(params_.kp_pos * pos_err[2], params_.vel_limit_z_mps),
    };

    // 2) Ошибка скорости → ось forward / цели крена-тангажа.
    const float vel_err[3] = {
        vel_target[0] - state.velocity_mps[0],
        vel_target[1] - state.velocity_mps[1],
        vel_target[2] - state.velocity_mps[2],
    };
    const float roll_target_rad = clamp(params_.kp_vel_lateral * vel_err[1], params_.max_tilt_rad);
    const float pitch_target_rad = clamp(params_.kp_vel_vertical * vel_err[2], params_.max_tilt_rad);

    // 3) Ошибка ориентации → оси roll/pitch/yaw (PID с анти-windup).
    mixer::Axes out;
    out.forward = clamp(params_.kp_vel_forward * vel_err[0], 1.0f);
    out.roll = roll_pid_.update(params_.roll, roll_target_rad - state.attitude.roll_rad, dt_s);
    out.pitch = pitch_pid_.update(params_.pitch, pitch_target_rad - state.attitude.pitch_rad, dt_s);
    out.yaw = yaw_pid_.update(params_.yaw, wrap_pi(yaw_target_rad_ - state.attitude.yaw_rad), dt_s);
    return out;
}

size_t bind_params(mavlink::ParamTable &table, Params &p)
{
    // Полная поверхность params (ADR-0005): каждое поле — параметр FC с
    // диапазоном правки (зажим при PARAM_SET). Имена — до 16 байт (param_id).
    struct Spec {
        const char *name;
        float *value;
        float min_v;
        float max_v;
    };
    const Spec specs[] = {
        // 1) позиция -> скорость (P + deadband, лимиты скорости)
        {"POS_KP", &p.kp_pos, 0.0f, 5.0f},
        {"POS_DBAND_M", &p.pos_deadband_m, 0.0f, 1.0f},
        {"VEL_LIM_XY_MPS", &p.vel_limit_xy_mps, 0.0f, 5.0f},
        {"VEL_LIM_Z_MPS", &p.vel_limit_z_mps, 0.0f, 5.0f},
        // 2) скорость -> оси/цели тангажа-крена (P)
        {"VEL_KP_FWD", &p.kp_vel_forward, 0.0f, 5.0f},
        {"VEL_KP_LAT", &p.kp_vel_lateral, 0.0f, 5.0f},
        {"VEL_KP_VERT", &p.kp_vel_vertical, 0.0f, 5.0f},
        {"TILT_MAX_RAD", &p.max_tilt_rad, 0.0f, 1.57f},
        // 3) ориентация -> оси (PID с анти-windup)
        {"PID_ROLL_KP", &p.roll.kp, 0.0f, 10.0f},
        {"PID_ROLL_KI", &p.roll.ki, 0.0f, 10.0f},
        {"PID_ROLL_KD", &p.roll.kd, 0.0f, 10.0f},
        {"PID_ROLL_ILIM", &p.roll.i_limit, 0.0f, 5.0f},
        {"PID_ROLL_OLIM", &p.roll.out_limit, 0.0f, 5.0f},
        {"PID_PITCH_KP", &p.pitch.kp, 0.0f, 10.0f},
        {"PID_PITCH_KI", &p.pitch.ki, 0.0f, 10.0f},
        {"PID_PITCH_KD", &p.pitch.kd, 0.0f, 10.0f},
        {"PID_PITCH_ILIM", &p.pitch.i_limit, 0.0f, 5.0f},
        {"PID_PITCH_OLIM", &p.pitch.out_limit, 0.0f, 5.0f},
        {"PID_YAW_KP", &p.yaw.kp, 0.0f, 10.0f},
        {"PID_YAW_KI", &p.yaw.ki, 0.0f, 10.0f},
        {"PID_YAW_KD", &p.yaw.kd, 0.0f, 10.0f},
        {"PID_YAW_ILIM", &p.yaw.i_limit, 0.0f, 5.0f},
        {"PID_YAW_OLIM", &p.yaw.out_limit, 0.0f, 5.0f},
    };
    size_t n = 0;
    for (const Spec &s : specs) {
        if (table.add(s.name, s.value, s.min_v, s.max_v)) {
            ++n;
        }
    }
    return n;
}

}  // namespace blimp::control
