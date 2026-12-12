#pragma once

#include "core/estimator/estimator.hpp"
#include "core/mixer/mixer.hpp"

#include <cstddef>

namespace blimp::mavlink {
class ParamTable;
}

namespace blimp::control {

// Задание контура управления.
struct Setpoint {
    bool position_hold = false;      // false — ручной режим (оси с пульта)
    float target_m[3] = {0.0f, 0.0f, 0.0f};
    mixer::Axes manual;              // ручные оси [-1, 1]
};

// Коэффициенты ПИД-регулятора одной оси.
struct PidGains {
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float i_limit = 0.5f;    // предел интегратора (в единицах выхода)
    float out_limit = 1.0f;  // предел выхода (ось [-1, 1])
};

// ПИД-состояние одной оси (коэффициенты — в Params, передаются в update()).
// Анти-windup: интегратор зажат ±i_limit + conditional integration
// (не накапливаем, если выход уже насыщен в сторону ошибки).
class Pid {
public:
    void reset();
    float update(const PidGains &gains, float error, float dt_s);

    float integrator() const { return integrator_; }

private:
    float integrator_ = 0.0f;
    float prev_error_ = 0.0f;
    bool has_prev_ = false;
};

// Параметры контура. Значения по умолчанию — заглушки под тюнинг.
// Все поля — в таблице параметров FC (bind_params, ADR-0005).
struct Params {
    // 1) Позиция → целевая скорость: P + deadband, выход зажат лимитом скорости.
    float kp_pos = 0.5f;             // (м) → (м/с)
    float pos_deadband_m = 0.05f;    // мёртвая зона по ошибке позиции
    float vel_limit_xy_mps = 1.0f;   // лимит горизонтальной скорости, м/с
    float vel_limit_z_mps = 0.5f;    // лимит вертикальной скорости, м/с

    // 2) Ошибка скорости → ось forward / цели крена-тангажа: P.
    float kp_vel_forward = 1.0f;     // (м/с) → ось forward [-1, 1]
    float kp_vel_lateral = 0.5f;     // (м/с) → крен (рад), зажат ±max_tilt_rad
    float kp_vel_vertical = 0.5f;    // (м/с) → тангаж (рад), зажат ±max_tilt_rad
    float max_tilt_rad = 0.35f;      // предел целей крена/тангажа (~20°)

    // 3) Ошибка ориентации → оси roll/pitch/yaw: PID с анти-windup.
    // Порядок: kp, ki, kd, i_limit, out_limit.
    PidGains roll{1.5f, 0.3f, 0.05f, 0.5f, 1.0f};
    PidGains pitch{1.5f, 0.3f, 0.05f, 0.5f, 1.0f};
    PidGains yaw{1.5f, 0.3f, 0.05f, 0.5f, 1.0f};
};

// Контур управления: rate/attitude PID + position hold поверх UWB-оценки.
//
// Ручной режим (!position_hold) — passthrough sp.manual.
// Стабилизированный/position_hold — каскад:
//   pos_err = target_m - position_m → [P + deadband] → vel_target (лимит скорости);
//   vel_err = vel_target - velocity_mps:
//     x (вперёд) → ось forward (P);
//     y (вправо) → крен roll_target (P, ±max_tilt) → [PID] → ось roll;
//     z (вниз)   → тангаж pitch_target (P, ±max_tilt) → [PID] → ось pitch;
//   удержание курса: yaw_target — курс на момент входа в position_hold
//   → [PID] → ось yaw.
// Все выходы зажаты [-1, 1]. Оси: forward/roll/pitch/yaw (см. mixer).
class Controller {
public:
    mixer::Axes update(const estimator::State &state, const Setpoint &sp, float dt_s);

    Params &params() { return params_; }
    const Params &params() const { return params_; }

    // Состояние PID-интеграторов — для телеметрии и тестов (анти-windup).
    const Pid &roll_pid() const { return roll_pid_; }
    const Pid &pitch_pid() const { return pitch_pid_; }
    const Pid &yaw_pid() const { return yaw_pid_; }

private:
    Params params_;
    Pid roll_pid_;
    Pid pitch_pid_;
    Pid yaw_pid_;
    bool heading_captured_ = false;
    float yaw_target_rad_ = 0.0f;
};

// Регистрирует ВСЕ параметры Params в таблице параметров FC (ADR-0005:
// полная поверхность наблюдаемости/управляемости — чтение и запись из
// любой точки цепи). Значения — живые указатели на поля (правка через
// PARAM_SET применяется немедленно; хранение RAM-only). Возвращает число
// зарегистрированных параметров.
size_t bind_params(mavlink::ParamTable &table, Params &p);

}  // namespace blimp::control
