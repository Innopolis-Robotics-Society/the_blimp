#include "rc_model.hpp"

#include <cmath>

namespace blimp::sim {
namespace {

// Допуск на накопление погрешности времени при сравнении расписания кадров.
constexpr double kTimeEpsS = 1e-9;

// Отображение norm -> ширина импульса (как в rc::decode_rc_channels).
constexpr double kUsCenter = 1500.0;
constexpr double kUsScale = 512.0;

double clamp_unit(double v)
{
    return v < -1.0 ? -1.0 : (v > 1.0 ? 1.0 : v);
}

}  // namespace

RcModel::RcModel(const RcModelParams &p) : params_(p), rng_(p.seed) {}

void RcModel::set_inputs(const float norm[rc::RcChannels::kCount])
{
    for (size_t i = 0; i < rc::RcChannels::kCount; ++i) {
        truth_.norm[i] = norm[i];
    }
}

bool RcModel::update(double dt_s)
{
    if (!(dt_s > 0.0) || params_.rate_hz <= 0.0) {
        return false;
    }
    time_s_ += dt_s;

    // Расписание кадров: кадр k на момент (k + 1) / rate_hz; между кадрами — тишина.
    const double period_s = 1.0 / params_.rate_hz;
    if (time_s_ + kTimeEpsS < static_cast<double>(frame_index_ + 1) * period_s) {
        return false;
    }
    ++frame_index_;

    // Потеря кадра: кадр не доставляется, линк «мёртв» до следующего принятого.
    if (rng_.uniform() < params_.loss_probability) {
        link_ok_ = false;
        return false;
    }

    for (size_t i = 0; i < rc::RcChannels::kCount; ++i) {
        // Дребезг: одно-кадровое отклонение канала на ±bounce_amplitude.
        double glitch = 0.0;
        if (rng_.uniform() < params_.bounce_probability) {
            const double sign = rng_.uniform() < 0.5 ? -1.0 : 1.0;
            glitch = sign * params_.bounce_amplitude;
        }
        const double noise = params_.noise_std * rng_.gaussian();
        const double v = clamp_unit(static_cast<double>(truth_.norm[i]) + glitch + noise);

        frame_.norm[i] = static_cast<float>(v);
        const double us = std::round(kUsCenter + v * kUsScale);
        const double us_clamped = us < rc::kRcUsMin ? rc::kRcUsMin
                                                    : (us > rc::kRcUsMax ? rc::kRcUsMax : us);
        frame_.us[i] = static_cast<uint16_t>(us_clamped);
    }
    link_ok_ = true;
    return true;
}

}  // namespace blimp::sim
