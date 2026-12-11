#include "imu_model.hpp"

#include <cmath>

namespace blimp::sim {
namespace {

// Допуск на накопление погрешности времени при сравнении расписания сэмплов.
constexpr double kTimeEpsS = 1e-9;

double clamp_range(double v, double range)
{
    if (range <= 0.0) {
        return v;
    }
    return v < -range ? -range : (v > range ? range : v);
}

}  // namespace

ImuModel::ImuModel(const ImuModelParams &p) : params_(p), rng_(p.seed)
{
    for (int i = 0; i < 3; ++i) {
        gyro_bias_[i] = p.gyro_bias_rps[i];
        accel_bias_[i] = p.accel_bias_mps2[i];
    }
}

void ImuModel::gyro_bias(double out_rps[3]) const
{
    for (int i = 0; i < 3; ++i) {
        out_rps[i] = gyro_bias_[i];
    }
}

void ImuModel::accel_bias(double out_mps2[3]) const
{
    for (int i = 0; i < 3; ++i) {
        out_mps2[i] = accel_bias_[i];
    }
}

bool ImuModel::update(double dt_s)
{
    if (!(dt_s > 0.0) || params_.rate_hz <= 0.0) {
        return false;
    }
    time_s_ += dt_s;

    // Медленный дрейф смещения (случайное блуждание): приращение пропорционально
    // sqrt(dt) — СКО блуждания растёт как sqrt(время).
    const double drift_scale = std::sqrt(dt_s);
    for (int i = 0; i < 3; ++i) {
        gyro_bias_[i] += params_.gyro_drift_std_rps * drift_scale * rng_.gaussian();
        accel_bias_[i] += params_.accel_drift_std_mps2 * drift_scale * rng_.gaussian();
    }

    // Расписание выдачи: сэмпл k на момент (k + 1) / rate_hz.
    const double period_s = 1.0 / params_.rate_hz;
    if (time_s_ + kTimeEpsS < static_cast<double>(sample_index_ + 1) * period_s) {
        return false;
    }

    for (int i = 0; i < 3; ++i) {
        const double gyro =
            truth_.gyro_rps[i] + gyro_bias_[i] + params_.gyro_noise_std_rps * rng_.gaussian();
        const double accel =
            truth_.accel_mps2[i] + accel_bias_[i] + params_.accel_noise_std_mps2 * rng_.gaussian();
        sample_.gyro_rps[i] = static_cast<float>(clamp_range(gyro, params_.gyro_range_rps));
        sample_.accel_mps2[i] = static_cast<float>(clamp_range(accel, params_.accel_range_mps2));
    }
    sample_.t_us = static_cast<uint32_t>(time_s_ * 1e6 + 0.5);
    ++sample_index_;
    return true;
}

}  // namespace blimp::sim
