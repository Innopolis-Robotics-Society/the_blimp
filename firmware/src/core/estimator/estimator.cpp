#include "core/estimator/estimator.hpp"

#include <cmath>

namespace blimp::estimator {
namespace {

constexpr float kPi = 3.14159265358979323846f;

// Приведение угла к диапазону [-pi, pi].
float wrap_pi(float angle_rad)
{
    return angle_rad - 2.0f * kPi * std::floor((angle_rad + kPi) / (2.0f * kPi));
}

}  // namespace


namespace {
// Окно усреднения и гейты неподвижности (см. GyroBiasCalibrator).
constexpr float kCalibWindowS = 2.0f;
constexpr float kCalibGyroLimitRps = 0.1f;    // |ω| каждой оси — «плата стоит»
constexpr float kCalibAccelGateMps2 = 2.0f;   // ||a| - g| — нет манёвра
constexpr float kGravityMps2 = 9.80665f;
}  // namespace

bool GyroBiasCalibrator::feed(const ImuSample &imu, float dt_s)
{
    if (ready_) {
        return true;
    }
    if (dt_s <= 0.0f) {
        // Некорректный шаг: сэмпл не накапливаем, окно не двигаем.
        return false;
    }
    const bool still =
        (imu.gyro_rps[0] > -kCalibGyroLimitRps && imu.gyro_rps[0] < kCalibGyroLimitRps) &&
        (imu.gyro_rps[1] > -kCalibGyroLimitRps && imu.gyro_rps[1] < kCalibGyroLimitRps) &&
        (imu.gyro_rps[2] > -kCalibGyroLimitRps && imu.gyro_rps[2] < kCalibGyroLimitRps);
    const float acc_norm2 = imu.accel_mps2[0] * imu.accel_mps2[0] +
                            imu.accel_mps2[1] * imu.accel_mps2[1] +
                            imu.accel_mps2[2] * imu.accel_mps2[2];
    const float acc_err = std::sqrt(acc_norm2) - kGravityMps2;
    const bool level = acc_err > -kCalibAccelGateMps2 && acc_err < kCalibAccelGateMps2;
    if (!still || !level) {
        // Движение/наклон — окно начинается заново.
        sum_[0] = sum_[1] = sum_[2] = 0.0f;
        window_s_ = 0.0f;
        return false;
    }
    for (size_t i = 0; i < 3; ++i) {
        sum_[i] += imu.gyro_rps[i] * dt_s;
    }
    window_s_ += dt_s;
    if (window_s_ < kCalibWindowS) {
        return false;
    }
    for (size_t i = 0; i < 3; ++i) {
        bias_[i] = sum_[i] / window_s_;
    }
    ready_ = true;
    return true;
}

void GyroBiasCalibrator::apply(ImuSample &imu) const
{
    if (!ready_) {
        return;
    }
    for (size_t i = 0; i < 3; ++i) {
        imu.gyro_rps[i] -= bias_[i];
    }
}

void Estimator::reset()
{
    state_ = State{};
    uwb_stale_s_ = 0.0f;
}

void Estimator::predict(const ImuSample &imu, float dt_s)
{
    if (dt_s <= 0.0f) {
        return;
    }

    // 1. Интегрирование гироскопа (кинематика Эйлера в линейном приближении,
    //    см. обоснование в заголовке: углы и скорости малы, члены связки
    //    tan(pitch)*omega пренебрежимо малы).
    state_.attitude.roll_rad = wrap_pi(state_.attitude.roll_rad + imu.gyro_rps[0] * dt_s);
    state_.attitude.pitch_rad = wrap_pi(state_.attitude.pitch_rad + imu.gyro_rps[1] * dt_s);
    // yaw — чистое интегрирование: компаса нет, коррекции не будет.
    state_.attitude.yaw_rad = wrap_pi(state_.attitude.yaw_rad + imu.gyro_rps[2] * dt_s);

    // 2. Комплементарная коррекция roll/pitch по акселерометру (только когда
    //    |a| близко к g — нет манёвра/вибрации, аксель "видит" гравитацию).
    const float ax = imu.accel_mps2[0];
    const float ay = imu.accel_mps2[1];
    const float az = imu.accel_mps2[2];
    const float accel_norm = std::sqrt(ax * ax + ay * ay + az * az);
    if (std::fabs(accel_norm - params_.gravity_mps2) <= params_.accel_gate_mps2) {
        // Статическая модель (оси: x — вперёд, y — вправо, z — вниз, при
        // покое аксель читает (0, 0, +g)):
        //   roll_acc  = atan2(ay, az)
        //   pitch_acc = atan2(-ax, sqrt(ay^2 + az^2))
        const float roll_acc = std::atan2(ay, az);
        const float pitch_acc = std::atan2(-ax, std::sqrt(ay * ay + az * az));

        state_.attitude.roll_rad = wrap_pi(state_.attitude.roll_rad +
            params_.acc_corr_gain * wrap_pi(roll_acc - state_.attitude.roll_rad));
        state_.attitude.pitch_rad = wrap_pi(state_.attitude.pitch_rad +
            params_.acc_corr_gain * wrap_pi(pitch_acc - state_.attitude.pitch_rad));
    }

    // 3. Свежесть UWB: если валидных сэмплов не было дольше таймаута —
    //    позиция/скорость считаются невалидными.
    if (state_.uwb_valid) {
        uwb_stale_s_ += dt_s;
        if (uwb_stale_s_ * 1000.0f > static_cast<float>(params_.uwb_timeout_ms)) {
            state_.uwb_valid = false;
        }
    }
}

void Estimator::update_uwb(const UwbSample &p, float dt_s)
{
    // Невалидный или устаревший сэмпл: позицию не обновляем, валидность
    // сбрасываем немедленно.
    if (!p.valid || p.age_ms > params_.uwb_timeout_ms) {
        state_.uwb_valid = false;
        return;
    }
    if (dt_s <= 0.0f) {
        return;
    }

    if (!state_.uwb_valid) {
        // Захват/перезахват трека: инициализируем позицию напрямую, чтобы не
        // «смазывать» оценку сглаживанием от старого положения.
        state_.position_m[0] = p.x_m;
        state_.position_m[1] = p.y_m;
        state_.position_m[2] = p.z_m;
        state_.uwb_valid = true;
        uwb_stale_s_ = 0.0f;
        // Скорость на тике захвата не оцениваем (нет осмысленной производной).
        return;
    }

    // Альфа-фильтр позиции: сходимость монотонная, стационарная ошибка нулевая
    // (на константном измерении x -> p).
    const float prev[3] = {state_.position_m[0], state_.position_m[1], state_.position_m[2]};
    const float meas[3] = {p.x_m, p.y_m, p.z_m};
    for (int i = 0; i < 3; ++i) {
        state_.position_m[i] += params_.uwb_pos_alpha * (meas[i] - state_.position_m[i]);
    }

    // Оценка скорости: производная отфильтрованной позиции (в установившемся
    // режиме запаздывание фильтра постоянно, производная точна), сглаженная
    // альфа-фильтром по той же схеме.
    for (int i = 0; i < 3; ++i) {
        const float v_raw = (state_.position_m[i] - prev[i]) / dt_s;
        state_.velocity_mps[i] += params_.uwb_vel_alpha * (v_raw - state_.velocity_mps[i]);
    }

    uwb_stale_s_ = 0.0f;
}

}  // namespace blimp::estimator
