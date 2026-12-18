// Аппаратный RNG STM32 (см. rng_stm32.hpp).

#include "drivers/rng_stm32.hpp"

#include <stm32f7xx_hal.h>

namespace blimp::drivers {

uint32_t random_u32()
{
    __HAL_RCC_RNG_CLK_ENABLE();
    RNG->CR |= RNG_CR_RNGEN;
    // Ограниченное ожидание: если RNG не ожил (нет PLL48CLK/сбой) — уходим
    // на фоллбэк, не вешая старт.
    for (uint32_t i = 0; i < 100000U; ++i) {
        if ((RNG->SR & RNG_SR_DRDY) != 0U) {
            const uint32_t r = RNG->DR;
            RNG->CR &= ~RNG_CR_RNGEN;
            return r;
        }
    }
    RNG->CR &= ~RNG_CR_RNGEN;
    return HAL_GetTick() ^ (DWT->CYCCNT << 8);
}

}  // namespace blimp::drivers
