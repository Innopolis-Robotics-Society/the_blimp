#include "uwb_model.hpp"

#include <cmath>

namespace blimp::sim {
namespace {

// Допуск на накопление погрешности времени при сравнении расписания измерений.
constexpr double kTimeEpsS = 1e-9;

}  // namespace

UwbModel::UwbModel(const UwbModelParams &p) : params_(p), rng_(p.seed) {}

void UwbModel::push(const Slot &s)
{
    if (count_ == kDelayBufferLen) {
        // Переполнение (delay*rate больше ёмкости): выбрасываем самое старое.
        head_ = (head_ + 1) % kDelayBufferLen;
        --count_;
    }
    buf_[(head_ + count_) % kDelayBufferLen] = s;
    ++count_;
}

bool UwbModel::pop_due(Slot *out)
{
    if (count_ == 0) {
        return false;
    }
    const Slot &front = buf_[head_];
    if (time_s_ + kTimeEpsS < front.t_release_s) {
        return false;  // ещё не созрело
    }
    *out = front;
    head_ = (head_ + 1) % kDelayBufferLen;
    --count_;
    return true;
}

bool UwbModel::update(double dt_s)
{
    if (!(dt_s > 0.0) || params_.rate_hz <= 0.0) {
        return false;
    }
    time_s_ += dt_s;

    // Съёмка измерения по расписанию: измерение k на момент (k + 1) / rate_hz.
    const double period_s = 1.0 / params_.rate_hz;
    if (time_s_ + kTimeEpsS >= static_cast<double>(meas_index_ + 1) * period_s) {
        Slot s;
        s.t_meas_s = time_s_;
        s.t_release_s = time_s_ + (params_.delay_s > 0.0 ? params_.delay_s : 0.0);
        s.x_m = truth_.x_m;
        s.y_m = truth_.y_m;
        s.z_m = truth_.z_m;
        push(s);
        ++meas_index_;
    }

    // Доставка созревших измерений; выход — последнее доставленное.
    bool delivered = false;
    Slot due;
    while (pop_due(&due)) {
        // Пропадание фикса («фикса нет») — по одному броску на измерение.
        const bool lost = rng_.uniform() < params_.dropout_probability;
        sample_.x_m = static_cast<float>(due.x_m + params_.noise_std_m[0] * rng_.gaussian());
        sample_.y_m = static_cast<float>(due.y_m + params_.noise_std_m[1] * rng_.gaussian());
        sample_.z_m = static_cast<float>(due.z_m + params_.noise_std_m[2] * rng_.gaussian());
        if (lost) {
            sample_.x_m = 0.0f;
            sample_.y_m = 0.0f;
            sample_.z_m = 0.0f;
        }
        sample_.valid = !lost;
        const double age_s = time_s_ - due.t_meas_s;
        sample_.age_ms = static_cast<uint16_t>(age_s * 1000.0 + 0.5);
        delivered = true;
    }
    return delivered;
}

}  // namespace blimp::sim
