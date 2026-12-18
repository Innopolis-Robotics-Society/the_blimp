// LED-индикация Mamba F722 APP (модуль board-слоя). См. board/led.hpp.

#include "board/led.hpp"

#include "blimp_config.h"

#include <stm32f7xx_hal.h>

namespace {

// Busy-wait задержка ≈0.3 с фазы: масштабируется под РЕАЛЬНЫЕ такты —
// конструктор и стартовые морги идут ДО настройки PLL (16 МГц HSI!),
// поэтому константы, калиброванные под 216 МГц, давали морги по ~3 с
// и ~65-секундную загрузку. Не завязана на SysTick/HAL.
void led_delay()
{
    const uint32_t iters = SystemCoreClock / 24U;  // ~7 циклов на итерацию
    for (volatile uint32_t i = 0; i < iters;) {
        i = i + 1;
    }
}

void led_write(bool on)
{
    // LED active-low (BLIMP_LED_ACTIVE_LOW): пин LOW = светодиод горит.
    const GPIO_PinState level =
        (BLIMP_LED_ACTIVE_LOW != 0) == on ? GPIO_PIN_RESET : GPIO_PIN_SET;
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, level);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, level);
}

}  // namespace

namespace blimp::board {

void led_blink(uint32_t count)
{
    // Мигаем ОБОИМИ LED (PC15/PC14) — защита от промаха по пинам.
    GPIO_InitTypeDef gpio = {};
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOC, &gpio);

    for (uint32_t i = 0; i < count; ++i) {
        led_write(true);
        led_delay();
        led_write(false);
        led_delay();
    }
}

void led_toggle()
{
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_15);
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_14);
}

void led_set(bool on)
{
    led_write(on);
}

// Стадия 0 + поиск индикации: прогоняем ВСЕ кандидаты-пины (LED0/LED1,
// частые статусные PC13, пищалка PB2, LED-лента PB3, PA15). Сырые регистры —
// работает и до HAL_Init. Если хоть где-то есть LED/пищалка — увидим/услышим.
// Порядок слотов (считай морги/звуки):
//   1: PC15  2: PC14  3: PC13  4: PB2 (пищалка!)  5: PB3  6: PA15
__attribute__((constructor)) void boot_stage_marker()
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;

    const struct { GPIO_TypeDef *port; uint32_t pin; } slots[] = {
        {GPIOC, 15}, {GPIOC, 14}, {GPIOC, 13}, {GPIOB, 2}, {GPIOB, 3}, {GPIOA, 15},
    };

    for (const auto &s : slots) {
        const uint32_t pinpos = s.pin;
        s.port->MODER = (s.port->MODER & ~(3U << (pinpos * 2U))) | (1U << (pinpos * 2U));
        s.port->OTYPER &= ~(1U << pinpos);
        s.port->OSPEEDR |= (3U << (pinpos * 2U));
        // два морга на слот; для PB2 — звук длиннее. Задержки масштабируются
        // под реальные такты (до PLL это 16 МГц — см. led_delay).
        const uint32_t half =
            SystemCoreClock / ((s.port == GPIOB && pinpos == 2) ? 6U : 24U);
        const int reps = (s.port == GPIOB && pinpos == 2) ? 1 : 2;
        for (int i = 0; i < reps; ++i) {
            s.port->BSRR = (1U << (pinpos + 16U));  // пин LOW — LED горит (active-low)
            for (volatile uint32_t d = 0; d < half;) {
                d = d + 1;
            }
            // Финал слота — LED ВЫКЛЮЧЕН: пин HIGH (LED на плате active-low,
            // см. BLIMP_LED_ACTIVE_LOW). Иначе слот «залипает» горящим.
            s.port->BSRR = (1U << pinpos);
            for (volatile uint32_t d = 0; d < half;) {
                d = d + 1;
            }
        }
    }
}

}  // namespace blimp::board
