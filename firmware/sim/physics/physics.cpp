#include "physics.hpp"

#include <algorithm>
#include <cmath>

namespace blimp::sim {
namespace {

constexpr double kGustPeriodS = 0.1;  // период обновления порывов ветра

double clamp_unit(float cmd)
{
    return std::clamp(static_cast<double>(cmd), -1.0, 1.0);
}

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
};

struct Quat {
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
};

Vec3 cross(const Vec3 &a, const Vec3 &b)
{
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

Quat quat_mul(const Quat &a, const Quat &b)
{
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quat quat_conj(const Quat &q)
{
    return {q.w, -q.x, -q.y, -q.z};
}

Quat quat_normalize(const Quat &q)
{
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

// Кватернион из углов Эйлера ZYX (yaw -> pitch -> roll).
Quat quat_from_euler(double roll, double pitch, double yaw)
{
    const double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
    return {cy * cp * cr + sy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            cy * sp * cr + sy * cp * sr,
            sy * cp * cr - cy * sp * sr};
}

// Углы Эйлера ZYX из кватерниона (gimbal lock при pitch = ±pi/2).
void quat_to_euler(const Quat &q, double &roll, double &pitch, double &yaw)
{
    roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z),
                      1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
    pitch = std::asin(sinp);
    yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// Поворот вектора: ося корпуса -> мир (q: мир <- корпус).
Vec3 rotate_body_to_world(const Quat &q, const Vec3 &v)
{
    const Vec3 qv{q.x, q.y, q.z};
    const Vec3 t = cross(qv, v);
    return {v.x + 2.0 * (q.w * t.x + (cross(qv, t)).x),
            v.y + 2.0 * (q.w * t.y + (cross(qv, t)).y),
            v.z + 2.0 * (q.w * t.z + (cross(qv, t)).z)};
}

// Поворот вектора: мир -> ося корпуса.
Vec3 rotate_world_to_body(const Quat &q, const Vec3 &v)
{
    return rotate_body_to_world(quat_conj(q), v);
}

// Умножение симметричной матрицы 3x3 на вектор.
Vec3 mat3_vec(const double m[3][3], const Vec3 &v)
{
    return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
}

// Решение m * x = b (формула Крамера; тензор инерции должен быть
// положительно определённым). Вырожденный тензор (det = 0) — нефизичные
// параметры: даём нулевое ускорение вместо inf/NaN в состоянии.
Vec3 mat3_solve(const double m[3][3], const Vec3 &b)
{
    const double det =
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
        m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
        m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (det == 0.0) {
        return {};
    }
    const double inv = 1.0 / det;
    return {
        inv * ((m[1][1] * m[2][2] - m[1][2] * m[2][1]) * b.x +
               (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * b.y +
               (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * b.z),
        inv * ((m[1][2] * m[2][0] - m[1][0] * m[2][2]) * b.x +
               (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * b.y +
               (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * b.z),
        inv * ((m[1][0] * m[2][1] - m[1][1] * m[2][0]) * b.x +
               (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * b.y +
               (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * b.z),
    };
}

// splitmix64 — замес seed в ненулевое состояние ГСЧ.
std::uint64_t mix_seed(std::uint32_t seed)
{
    std::uint64_t z = static_cast<std::uint64_t>(seed) + 0x9E3779B97F4A7C15ull;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

// xorshift64 — детерминированный ГСЧ без зависимостей.
std::uint64_t xorshift64(std::uint64_t &s)
{
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return s;
}

// Случайное число в [-1, 1) из 53 бит мантиссы.
double rng_sym(std::uint64_t &s)
{
    return static_cast<double>(xorshift64(s) >> 11) * (1.0 / 4503599627370496.0) -
           1.0;
}

}  // namespace

void Physics::init_wind()
{
    gust_rng_ = mix_seed(params_.wind_seed);
    wind_ = {params_.wind_x_mps, params_.wind_y_mps, params_.wind_z_mps};
}

// Порывы: фильтр Орнштейна-Уленбека по случайному шуму (ГСЧ с seed) с
// фиксированным периодом обновления — детерминированно при фиксированном dt.
// |порыв| < wind_gust_mps по построению.
void Physics::update_wind(double dt_s)
{
    const Params &p = params_;
    gust_timer_s_ += dt_s;
    while (gust_timer_s_ >= kGustPeriodS) {
        gust_timer_s_ -= kGustPeriodS;
        const double tau = std::max(p.wind_gust_tau_s, kGustPeriodS);
        const double alpha = std::exp(-kGustPeriodS / tau);
        const double gain = (1.0 - alpha) * p.wind_gust_mps;
        gust_x_mps_ = alpha * gust_x_mps_ + gain * rng_sym(gust_rng_);
        gust_y_mps_ = alpha * gust_y_mps_ + gain * rng_sym(gust_rng_);
        gust_z_mps_ = alpha * gust_z_mps_ + gain * rng_sym(gust_rng_);
    }
    wind_ = {p.wind_x_mps + gust_x_mps_,
             p.wind_y_mps + gust_y_mps_,
             p.wind_z_mps + gust_z_mps_};
}

void Physics::set_state(const PhysicsState &s)
{
    state_ = s;
    // Ориентация задаётся углами Эйлера (обратная совместимость: сценарии
    // этапа А ставят только yaw_rad); поля кватерниона пересчитываются.
    const Quat q = quat_from_euler(state_.roll_rad, state_.pitch_rad,
                                   state_.yaw_rad);
    state_.qw = q.w;
    state_.qx = q.x;
    state_.qy = q.y;
    state_.qz = q.z;
}

void Physics::step(double dt_s)
{
    if (!(dt_s > 0.0)) {
        return;
    }

    const Params &p = params_;
    update_wind(dt_s);

    // Ориентация: кватернион — источник истины.
    const Quat q{state_.qw, state_.qx, state_.qy, state_.qz};

    // Скорости в осях корпуса (x — вперёд, y — влево, z — вверх) и
    // относительно воздуха.
    const Vec3 v_world{state_.vx_mps, state_.vy_mps, state_.vz_mps};
    const Vec3 v_body = rotate_world_to_body(q, v_world);
    const Vec3 wind_body =
        rotate_world_to_body(q, {wind_.x_mps, wind_.y_mps, wind_.z_mps});
    const Vec3 v_air{v_body.x - wind_body.x,
                     v_body.y - wind_body.y,
                     v_body.z - wind_body.z};

    // Сопротивление по осям корпуса: линейное + квадратичное
    // (от скорости относительно воздуха).
    const double drag_u =
        -(p.drag_lin_x * v_air.x + p.drag_quad_x * v_air.x * std::fabs(v_air.x));
    const double drag_v =
        -(p.drag_lin_y * v_air.y + p.drag_quad_y * v_air.y * std::fabs(v_air.y));
    const double drag_w =
        -(p.drag_lin_z * v_air.z + p.drag_quad_z * v_air.z * std::fabs(v_air.z));

    // Тяга моторов -> сила в плоскости корпуса + момент рыскания от рычага
    // (pos x dir) и асимметрии (yaw_gain).
    double thrust_x = 0.0;
    double thrust_y = 0.0;
    double yaw_moment = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double t = clamp_unit(commands_.m[i]) * p.thrust_max_n;
        const MotorParams &m = p.motors[i];
        thrust_x += t * m.dir_x;
        thrust_y += t * m.dir_y;
        yaw_moment += t * (m.pos_x_m * m.dir_y - m.pos_y_m * m.dir_x + m.yaw_gain);
    }

    // Тяжесть (в ЦМ) + архимедова сила (в ЦП): суммарная сила — по мировой
    // вертикали (постоянный избыток/дефицит плавучести), момент маятника
    // ЦМ/ЦП — от смещения ЦП (гравитация в ЦМ момента не даёт).
    const Vec3 up_body = rotate_world_to_body(q, {0.0, 0.0, 1.0});
    const double b_total = p.mass_kg * p.gravity_mps2 + p.buoyancy_n;
    const Vec3 cb{p.cb_x_m, p.cb_y_m, p.cb_z_m};
    Vec3 moment = cross(cb, {b_total * up_body.x, b_total * up_body.y,
                             b_total * up_body.z});

    // Демпфирование угловых скоростей по осям корпуса.
    const double w_roll = state_.roll_rate_rps;
    const double w_pitch = state_.pitch_rate_rps;
    const double w_yaw = state_.yaw_rate_rps;
    moment.x += -(p.roll_damp_lin * w_roll +
                  p.roll_damp_quad * w_roll * std::fabs(w_roll));
    moment.y += -(p.pitch_damp_lin * w_pitch +
                  p.pitch_damp_quad * w_pitch * std::fabs(w_pitch));
    moment.z += yaw_moment - (p.yaw_damp_lin * w_yaw +
                              p.yaw_damp_quad * w_yaw * std::fabs(w_yaw));

    // Суммарная сила в осях корпуса: тяга + сопротивление + плавучесть.
    const Vec3 f_body{thrust_x + drag_u + p.buoyancy_n * up_body.x,
                      thrust_y + drag_v + p.buoyancy_n * up_body.y,
                      drag_w + p.buoyancy_n * up_body.z};

    // Поступательное движение: (m + a) dv/dt = F - w x ((m + a) v);
    // мировое ускорение = R (dv/dt + w x v).
    const Vec3 omega{w_roll, w_pitch, w_yaw};
    const Vec3 m_eff{p.mass_kg + p.added_mass_x_kg,
                     p.mass_kg + p.added_mass_y_kg,
                     p.mass_kg + p.added_mass_z_kg};
    const Vec3 p_mom{m_eff.x * v_body.x, m_eff.y * v_body.y,
                     m_eff.z * v_body.z};
    const Vec3 f_corr = cross(omega, p_mom);
    const Vec3 acc_body{(f_body.x - f_corr.x) / m_eff.x,
                        (f_body.y - f_corr.y) / m_eff.y,
                        (f_body.z - f_corr.z) / m_eff.z};
    const Vec3 v_corr = cross(omega, v_body);
    const Vec3 acc_world =
        rotate_body_to_world(q, {acc_body.x + v_corr.x, acc_body.y + v_corr.y,
                                 acc_body.z + v_corr.z});

    // Вращательное движение: (I + Ia) dw/dt = M - w x ((I + Ia) w)
    //   - v x ((m + a) v); последнее слагаемое — момент Манка, обязательная
    // пара поступательному Кориолису при анизотропных добавленных массах
    // (без него суммарная кинетическая энергия не сохраняется).
    const double im[3][3] = {
        {p.roll_inertia_kgm2 + p.added_inertia_roll_kgm2, p.inertia_xy_kgm2,
         p.inertia_xz_kgm2},
        {p.inertia_xy_kgm2, p.pitch_inertia_kgm2 + p.added_inertia_pitch_kgm2,
         p.inertia_yz_kgm2},
        {p.inertia_xz_kgm2, p.inertia_yz_kgm2,
         p.yaw_inertia_kgm2 + p.added_inertia_yaw_kgm2},
    };
    const Vec3 im_omega = mat3_vec(im, omega);
    const Vec3 m_corr = cross(omega, im_omega);
    const Vec3 m_munk = cross(v_body, p_mom);  // v x ((m + a) v)
    const Vec3 acc_omega =
        mat3_solve(im, {moment.x - m_corr.x - m_munk.x,
                        moment.y - m_corr.y - m_munk.y,
                        moment.z - m_corr.z - m_munk.z});

    // Semi-implicit Euler: сначала скорости, затем позиции на новых скоростях.
    state_.vx_mps += acc_world.x * dt_s;
    state_.vy_mps += acc_world.y * dt_s;
    state_.vz_mps += acc_world.z * dt_s;
    state_.roll_rate_rps = w_roll + acc_omega.x * dt_s;
    state_.pitch_rate_rps = w_pitch + acc_omega.y * dt_s;
    state_.yaw_rate_rps = w_yaw + acc_omega.z * dt_s;

    state_.x_m += state_.vx_mps * dt_s;
    state_.y_m += state_.vy_mps * dt_s;
    state_.z_m += state_.vz_mps * dt_s;

    // Кватернион: q += 0.5 * q x (0, w) * dt, нормировка. Без вращения (нулевые
    // скорости) кватернион не трогаем — точность старых сценариев этапа А.
    const Quat wq{0.0, state_.roll_rate_rps, state_.pitch_rate_rps,
                  state_.yaw_rate_rps};
    const Quat dq_raw = quat_mul(q, wq);
    const double k = 0.5 * dt_s;
    const Quat dq{dq_raw.w * k, dq_raw.x * k, dq_raw.y * k, dq_raw.z * k};
    if (dq.w != 0.0 || dq.x != 0.0 || dq.y != 0.0 || dq.z != 0.0) {
        const Quat qn = quat_normalize({q.w + dq.w, q.x + dq.x, q.y + dq.y,
                                        q.z + dq.z});
        state_.qw = qn.w;
        state_.qx = qn.x;
        state_.qy = qn.y;
        state_.qz = qn.z;
    }

    // Углы Эйлера (ZYX) из кватерниона — для телеметрии и сценариев.
    const Quat q_out{state_.qw, state_.qx, state_.qy, state_.qz};
    quat_to_euler(q_out, state_.roll_rad, state_.pitch_rad, state_.yaw_rad);
}

}  // namespace blimp::sim
