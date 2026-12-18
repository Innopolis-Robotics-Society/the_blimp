#pragma once

// Вывод моторов: арминг + действия failsafe поверх смесителя, кадры DShot.
//
// Здесь — только чистая логика (core): железа таймеров/DMA нет, драйвер
// (TIM3/TIM1 + DMA, пины из blimp_config.h) — в src/drivers/ (задача A5).
// Число моторов и матрица смешивания — в core/mixer.

#include "core/failsafe/failsafe.hpp"

#include <cstddef>
#include <cstdint>

namespace blimp::motors {

// Моторы борта (матрица смесителя — 4 мотора).
constexpr size_t kMotors = 4;

// DShot: кадр 16 бит = 11 бит тяги + бит запроса телеметрии + 4 бита CRC
// (xor четырёх ниббл значения). Кадр шлётся LSB-первым (драйвер решает,
// как генерировать биты: DShot300/600).
constexpr uint16_t kThrottleMax = 2047;
// Диапазон тяги DShot: 0 — стоп/обезврежен, 1..47 — команды (не используем),
// 48..2047 — тяга (48 — холостой ход во включённом состоянии).
constexpr uint16_t kThrottleMin = 48;

// Кадр DShot для значения тяги (0..2047) и запроса телеметрии.
uint16_t dshot_frame(uint16_t throttle, bool telemetry_request);

// Длина бита DShot в тактах CPU: sysclk / (ставка в кбит/с * 1000).
// Например: 216 МГц / 600 кбит/с = 360 тактов на бит (1.67 мкс).
// Осторожно: ставка — КБИТ/с! (исторический баг: делили на 600 без *1000 —
// бит получался в 1000 раз длиннее, цикл падал до ~9 Гц.)
uint32_t dshot_bit_cycles(uint32_t sysclk_hz, uint32_t rate_kbps);

// Политика вывода моторов: применяет арминг и решения монитора безопасности
// (failsafe::Action) к выходу смесителя. Смысл действий — как в модели
// failsafe: Kill — всё в ноль и разарминг (нужен повторный арминг), Hold —
// удержать последнюю тягу, None — следовать смесителю.
class MotorOutput {
public:
    // mixer_out[i] — тяга [0..1] из смесителя; action — решение монитора;
    // dt_s — шаг вызова (для сглаживания тяги: RC приходит ступенями ~5 Гц).
    void update(const float *mixer_out, failsafe::Action action, float dt_s);

    // Арминг по RC-переключателю (сигнал в мкс) с учётом действия failsafe:
    // подъём до >= 1700 — арминг, сброс < 1300 — разарминг (гистерезис).
    // Kill — стоп и латч «нужен полный цикл переключателя»; латч СНИМАЕТСЯ
    // положением «вниз» ПОСЛЕ обработки Kill (иначе периодические Kill в
    // паузах радиолинка отравляли латч и арминг не срабатывал никогда).
    void update_arming(uint16_t switch_us, failsafe::Action action);

    void set_armed(bool armed);
    bool armed() const { return armed_; }

    // Тяга мотора i (0..2047) после политики; 0 — стоп.
    uint16_t throttle(size_t motor) const;
    // Готовый кадр DShot (с CRC) для отправки драйвером.
    uint16_t frame(size_t motor) const;

private:
    uint16_t out_[kMotors] = {0, 0, 0, 0};
    float smooth_[kMotors] = {0.0f, 0.0f, 0.0f, 0.0f};
    bool armed_ = false;
    bool switch_high_ = false;
    bool kill_latched_ = false;
};

// Пороги переключателя арминга, мкс.
constexpr uint16_t kArmSwitchUs = 1700;
constexpr uint16_t kDisarmSwitchUs = 1300;

}  // namespace blimp::motors
