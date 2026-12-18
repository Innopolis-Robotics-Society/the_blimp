// Политика вывода моторов и кадры DShot: см. заголовок.

#include "core/motors/motor_output.hpp"

#include "blimp_config.h"

#include <cmath>

namespace blimp::motors {

uint32_t dshot_bit_cycles(uint32_t sysclk_hz, uint32_t rate_kbps)
{
    return rate_kbps == 0U ? 0U : sysclk_hz / (rate_kbps * 1000U);
}

uint16_t dshot_frame(uint16_t throttle, bool telemetry_request)
{
    if (throttle > kThrottleMax) {
        throttle = kThrottleMax;
    }
    // Значение: 11 бит тяги + бит телеметрии (младший).
    const uint16_t value =
        static_cast<uint16_t>((throttle << 1) | (telemetry_request ? 1U : 0U));
    // CRC — xor четырёх ниббл 12-битного значения.
    const uint16_t crc = static_cast<uint16_t>(
        (value ^ (value >> 4) ^ (value >> 8)) & 0x0FU);
    return static_cast<uint16_t>((value << 4) | crc);
}

void MotorOutput::set_armed(bool armed)
{
    armed_ = armed;
    if (!armed_) {
        for (size_t i = 0; i < kMotors; ++i) {
            out_[i] = 0;
            smooth_[i] = 0.0f;  // стоп мгновенно, без сглаживания
        }
    }
}

void MotorOutput::update_arming(uint16_t switch_us, failsafe::Action action)
{
    if (action == failsafe::Action::Kill) {
        // Критическая ситуация: стоп + запрет повторного арминга до цикла
        // переключателем (латч снимается положением «вниз» — ниже).
        kill_latched_ = true;
        set_armed(false);
    }
    if (switch_us < kDisarmSwitchUs) {
        // «Вниз»: разарминг и снятие латча — после обработки Kill, чтобы
        // периодические Kill (паузы радиолинка) не отравляли латч.
        switch_high_ = false;
        kill_latched_ = false;
        set_armed(false);
    } else if (switch_us >= kArmSwitchUs && !switch_high_) {
        // Фронт подъёма: арминг — если латч не взведён.
        switch_high_ = true;
        if (!kill_latched_) {
            set_armed(true);
        }
    }
}

void MotorOutput::update(const float *mixer_out, failsafe::Action action, float dt_s)
{
    if (action == failsafe::Action::Kill) {
        // Страховка: при Kill тяга всегда в ноль МГНОВЕННО (латч — в update_arming).
        set_armed(false);
        return;
    }
    if (!armed_) {
        return;
    }
    if (action == failsafe::Action::Hold) {
        // Удержание: последняя тяга не меняется.
        return;
    }
    // Сглаживание: RC приходит ступенями (~5 Гц) — двигаем тягу к цели
    // экспоненциально (BLIMP_THROTTLE_SMOOTH_MS), чтобы мотор не дёргался.
    float alpha = 1.0f;
    if (BLIMP_THROTTLE_SMOOTH_MS > 0U) {
        const float tau_s = static_cast<float>(BLIMP_THROTTLE_SMOOTH_MS) * 1e-3f;
        alpha = dt_s / (tau_s + dt_s);
        if (alpha > 1.0f) {
            alpha = 1.0f;
        }
    }
    for (size_t i = 0; i < kMotors; ++i) {
        float x = mixer_out[i];
        if (x < 0.0f) {
            x = 0.0f;
        }
        if (x > 1.0f) {
            x = 1.0f;
        }
        const float diff = x - smooth_[i];
        smooth_[i] += diff * alpha;
        // В пределах шага квантования DShot (1 LSB) — фиксируем цель:
        // иначе экспонента вечно не доезжает (дрожание/смещение на 1 шаг).
        if (diff < 0.5f / static_cast<float>(kThrottleMax - kThrottleMin) &&
            diff > -0.5f / static_cast<float>(kThrottleMax - kThrottleMin)) {
            smooth_[i] = x;
        }
        out_[i] = static_cast<uint16_t>(
            kThrottleMin + std::lroundf(smooth_[i] * static_cast<float>(kThrottleMax - kThrottleMin)));
    }
}

uint16_t MotorOutput::throttle(size_t motor) const
{
    return motor < kMotors ? out_[motor] : 0;
}

uint16_t MotorOutput::frame(size_t motor) const
{
    return dshot_frame(throttle(motor), false);
}

}  // namespace blimp::motors
