// DShot бит-бэнгом: см. заголовок. Тайминг — по datasheet DShot
// («1» = 75% бит-периода, «0» = 37.5%) и BLIMP_DSHOT_RATE.

#include "drivers/dshot_stm32.hpp"

#include "blimp_config.h"

#include <stm32f7xx_hal.h>

namespace {

struct MotorPin {
    GPIO_TypeDef *port;
    uint16_t pin;
};

constexpr MotorPin kMotorPins[blimp::motors::kMotors] = {
    {BLIMP_DSHOT_M1_PORT, BLIMP_DSHOT_M1_PIN},
    {BLIMP_DSHOT_M2_PORT, BLIMP_DSHOT_M2_PIN},
    {BLIMP_DSHOT_M3_PORT, BLIMP_DSHOT_M3_PIN},
    {BLIMP_DSHOT_M4_PORT, BLIMP_DSHOT_M4_PIN},
};

// Пауза сброса между кадрами (мкс): ESC сбрасывает приём кадра после ~12 мкс
// простоя; берём с запасом.
constexpr uint32_t kFrameGapUs = 20;

}  // namespace

namespace blimp::drivers {

bool Stm32Dshot::init()
{
    // DWT cycle counter — источник точного тайминга битов.
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    ready_ = true;
    return true;
}

void Stm32Dshot::delay_cycles(uint32_t cycles)
{
    const uint32_t start = DWT->CYCCNT;
    while (static_cast<uint32_t>(DWT->CYCCNT - start) < cycles) {
    }
}

void Stm32Dshot::send_frame(uint8_t motor, uint16_t frame)
{
    const MotorPin &mp = kMotorPins[motor];
    // Бит-период и фронты (целые такты): «1» — 75% периода, «0» — 37.5%.
    // Ставка — кбит/с (см. motors::dshot_bit_cycles — там же юнит-тесты).
    const uint32_t period =
        blimp::motors::dshot_bit_cycles(SystemCoreClock, BLIMP_DSHOT_RATE);
    const uint32_t one_high = period - period / 4U;   // 0.75T
    const uint32_t zero_high = period / 2U - period / 8U;  // 0.375T

    __disable_irq();  // кадр должен выйти без растяжения по тактам
    for (int bit = 15; bit >= 0; --bit) {
        const bool one = ((frame >> bit) & 1U) != 0U;
        mp.port->BSRR = mp.pin;  // HIGH
        delay_cycles(one ? one_high : zero_high);
        mp.port->BSRR = static_cast<uint32_t>(mp.pin) << 16;  // LOW
        delay_cycles(one ? (period - one_high) : (period - zero_high));
    }
    __enable_irq();

    delay_cycles(SystemCoreClock / 1000000U * kFrameGapUs);
}

void Stm32Dshot::send(const uint16_t (&frames)[blimp::motors::kMotors])
{
    if (!ready_) {
        return;
    }
    for (uint8_t i = 0; i < blimp::motors::kMotors; ++i) {
        send_frame(i, frames[i]);
    }
}

}  // namespace blimp::drivers
