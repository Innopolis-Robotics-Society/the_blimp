#pragma once

// Физика виртуального дирижабля — этап Б (полная 6-DOF модель),
// см. ../backlog/software-plan.md, раздел 3.1.
//
// Степени свободы: позиция (x, y, z) в локальных координатах зала (z вверх),
// ориентация кватернионом (плюс углы Эйлера ZYX roll/pitch/yaw для
// телеметрии и сценариев), линейные скорости vx, vy, vz (мировые оси, как в
// телеметрии LOCAL_POSITION_NED) и угловые скорости крена/тангажа/рыскания.
//
// Силы и моменты:
//   * тяга 4 моторов (команды ±1, bidirectional) по геометрии крепления —
//     сила в плоскости корпуса + момент рыскания от рычага/асимметрии;
//   * линейное + квадратичное сопротивление по осям корпуса — от скорости
//     относительно воздуха (ветер участвует в относительной скорости);
//   * демпфирование угловых скоростей (крен/тангаж/рыскание);
//   * тяжесть (в ЦМ) и архимедова сила (в ЦП): суммарная вертикальная сила —
//     постоянный избыток/дефицит плавучести buoyancy_n; момент маятника
//     ЦМ/ЦП — от смещения центра плавучести (cb_*_m) относительно ЦМ
//     (ключевая механика дирижабля);
//   * добавленные массы (инерция среды) — в инерционных членах, диагональные
//     в осях корпуса; тензор инерции — симметричный 3x3 (главные оси +
//     произведения инерции).
//
// Уравнения движения (в осях корпуса: v — линейная скорость, w — угловая):
//   (m + a) dv/dt = F - w x ((m + a) v);   мировое ускорение = R (dv/dt + w x v)
//   (I + Ia) dw/dt = M - w x ((I + Ia) w) - v x ((m + a) v)
// Слагаемое v x ((m + a) v) — момент Манка: связка поступательного и
// вращательного движения при анизотропных добавленных массах; вместе с
// поступательным Кориолисом обеспечивает точное сохранение кинетической
// энергии в изолированной системе.
// Интегрирование: semi-implicit Euler, фиксированный dt через step(dt),
// детерминированно (порывы ветра — ГСЧ с seed). Чистый C++, без HAL.
//
// Согласование состояния (важно для обратной совместимости):
//   * ориентация ЗАДАЁТСЯ углами Эйлера roll_rad/pitch_rad/yaw_rad (ZYX):
//     set_state() пересчитывает из них поля кватерниона qw..qz;
//   * после каждого step() кватернион — источник истины: углы Эйлера и
//     yaw_rad пересчитываются из него (gimbal lock при pitch = ±pi/2);
//   * yaw_rate_rps — проекция угловой скорости на ось z корпуса (wz);
//   * добавление новых полей/параметров не ломает старые сценарии этапа А:
//     при нулевых крене/тангаже, добавленных массах и ветре динамика
//     совпадает с этапом А.

#include <cstdint>

namespace blimp::sim {

struct MotorCommands {
    float m[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // -1..1, bidirectional
};

struct PhysicsState {
    double x_m = 0.0, y_m = 0.0, z_m = 0.0;      // локальные координаты зала
    double yaw_rad = 0.0;
    double vx_mps = 0.0, vy_mps = 0.0, vz_mps = 0.0;
    double yaw_rate_rps = 0.0;
    // --- этап Б ---
    double roll_rad = 0.0, pitch_rad = 0.0;      // углы Эйлера ZYX (мир <- корпус)
    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;  // ориентация (выводится из углов)
    double roll_rate_rps = 0.0, pitch_rate_rps = 0.0;  // угловые скорости осяx
                                                       // корпуса x/y (wz — yaw_rate_rps)
};

// Текущий ветер (мировые оси): постоянный + порыв.
struct WindVector {
    double x_mps = 0.0, y_mps = 0.0, z_mps = 0.0;
};

// Один мотор: позиция крепления в плоскости корпуса, направление тяги в
// осях корпуса (x — вперёд, y — влево) и вклад в момент рыскания.
// Момент рыскания от тяги T:
//   M = T * (pos_x_m * dir_y - pos_y_m * dir_x + yaw_gain)
// Первое слагаемое — рычаг (r x F), второе — асимметрия/паразитный момент.
struct MotorParams {
    double pos_x_m = 0.0;
    double pos_y_m = 0.0;
    double dir_x = 1.0;
    double dir_y = 0.0;
    double yaw_gain = 0.0;
};

struct Params {
    double mass_kg = 2.0;
    double yaw_inertia_kgm2 = 1.5;

    double thrust_max_n = 1.0;  // тяга одного мотора при команде 1

    // Сопротивление по осям корпуса: F = -(lin*v + quad*v*|v|).
    double drag_lin_x = 0.5, drag_lin_y = 0.8, drag_lin_z = 1.0;    // Н*с/м
    double drag_quad_x = 0.8, drag_quad_y = 1.2, drag_quad_z = 1.5;  // Н*с^2/м^2

    // Демпфирование рыскания: M = -(yaw_damp_lin*r + yaw_damp_quad*r*|r|).
    double yaw_damp_lin = 0.4;
    double yaw_damp_quad = 0.3;

    double buoyancy_n = 0.0;  // постоянная вертикальная сила (+вверх)

    // Геометрия моторов: 0 — передний левый, 1 — передний правый,
    // 2 — задний левый, 3 — задний правый.
    MotorParams motors[4] = {
        {0.6, 0.35},
        {0.6, -0.35},
        {-0.6, 0.35},
        {-0.6, -0.35},
    };

    // --- этап Б (6-DOF) ---
    // Тензор инерции в осях корпуса (симметричный; yaw_inertia_kgm2 — Izz).
    double roll_inertia_kgm2 = 1.2;   // Ixx
    double pitch_inertia_kgm2 = 1.2;  // Iyy
    double inertia_xy_kgm2 = 0.0;
    double inertia_xz_kgm2 = 0.0;
    double inertia_yz_kgm2 = 0.0;

    // Добавленные массы (инерция среды), диагональные в осях корпуса.
    double added_mass_x_kg = 0.0, added_mass_y_kg = 0.0, added_mass_z_kg = 0.0;
    double added_inertia_roll_kgm2 = 0.0, added_inertia_pitch_kgm2 = 0.0,
           added_inertia_yaw_kgm2 = 0.0;

    // Центр плавучести (ЦП) относительно ЦМ, ося корпуса (маятник ЦМ/ЦП).
    double cb_x_m = 0.0, cb_y_m = 0.0, cb_z_m = 0.05;

    // Свободное падение: сила тяжести m*g в ЦМ и архимедова сила
    // B = m*g + buoyancy_n в ЦП (суммарная сила — buoyancy_n).
    double gravity_mps2 = 9.81;

    // Демпфирование крена/тангажа: M = -(lin*w + quad*w*|w|) по осям корпуса.
    double roll_damp_lin = 0.4, roll_damp_quad = 0.3;
    double pitch_damp_lin = 0.4, pitch_damp_quad = 0.3;

    // Ветер (мировые оси): постоянный + детерминированные порывы.
    double wind_x_mps = 0.0, wind_y_mps = 0.0, wind_z_mps = 0.0;
    double wind_gust_mps = 0.0;    // амплитуда порывов (макс. |отклонение|)
    double wind_gust_tau_s = 2.0;  // время корреляции порывов
    std::uint32_t wind_seed = 1;   // seed ГСЧ порывов (детерминизм)
};

class Physics {
public:
    Physics() { init_wind(); }
    explicit Physics(const Params &p) : params_(p) { init_wind(); }

    void set_commands(const MotorCommands &c) { commands_ = c; }
    // Начальное состояние (сценарии и тесты); шаг детерминирован.
    // Ориентация задаётся углами Эйлера (roll_rad/pitch_rad/yaw_rad).
    void set_state(const PhysicsState &s);
    void step(double dt_s);
    const PhysicsState &state() const { return state_; }
    const Params &params() const { return params_; }
    const WindVector &wind() const { return wind_; }

private:
    void init_wind();
    void update_wind(double dt_s);

    Params params_;
    MotorCommands commands_;
    PhysicsState state_;
    // Ветер: постоянный + порыв (ГСЧ xorshift64 с seed, обновление с
    // фиксированным периодом — детерминированно при фиксированном dt).
    WindVector wind_;
    double gust_x_mps_ = 0.0, gust_y_mps_ = 0.0, gust_z_mps_ = 0.0;
    double gust_timer_s_ = 0.0;
    std::uint64_t gust_rng_ = 0;
};

}  // namespace blimp::sim
