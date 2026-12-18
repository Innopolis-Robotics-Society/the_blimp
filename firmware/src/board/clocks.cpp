// Тактирование Mamba F722 APP (модуль board-слоя). См. board/clocks.hpp.

#include "board/clocks.hpp"

#include "board/board.hpp"
#include "blimp_config.h"

#include <stm32f7xx_hal.h>

extern "C" void Error_Handler(void);

namespace {

// Делитель шины APB: ближайший стандартный (1/2/4/8/16), не выше max_hz.
uint32_t apb_prescaler(uint32_t sysclk_hz, uint32_t max_hz)
{
    const uint32_t div = (sysclk_hz + max_hz - 1U) / max_hz;
    if (div <= 1U) {
        return RCC_HCLK_DIV1;
    }
    if (div <= 2U) {
        return RCC_HCLK_DIV2;
    }
    if (div <= 4U) {
        return RCC_HCLK_DIV4;
    }
    if (div <= 8U) {
        return RCC_HCLK_DIV8;
    }
    return RCC_HCLK_DIV16;
}

}  // namespace

namespace blimp::board {

// Перевод часов в «чистое» состояние: SYSCLK := HSI, PLL и HSE выключены.
// Нужно (а) перед настройкой PLL (HAL_RCC_OscConfig отказывается её
// перенастраивать, пока PLL — источник SYSCLK — «грязный» старт после Go из
// ROM-DFU, AN2606) и (б) перед прыжком в system memory (AN2606 §4.1).
// false — часы не стабилизировались в отведённый предел ожиданий.
bool clocks_to_hsi()
{
    __HAL_RCC_HSI_ENABLE();
    for (uint32_t i = 0; __HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY) == RESET; ++i) {
        if (i > 1000000U) {
            return false;
        }
    }
    if (__HAL_RCC_GET_SYSCLK_SOURCE() != RCC_SYSCLKSOURCE_STATUS_HSI) {
        __HAL_RCC_SYSCLK_CONFIG(RCC_SYSCLKSOURCE_HSI);
        for (uint32_t i = 0;
             __HAL_RCC_GET_SYSCLK_SOURCE() != RCC_SYSCLKSOURCE_STATUS_HSI; ++i) {
            if (i > 1000000U) {
                return false;
            }
        }
    }
    __HAL_RCC_PLL_DISABLE();
    for (uint32_t i = 0; __HAL_RCC_GET_FLAG(RCC_FLAG_PLLRDY) != RESET; ++i) {
        if (i > 1000000U) {
            return false;
        }
    }
    __HAL_RCC_HSE_CONFIG(RCC_HSE_OFF);
    return true;
}

// Тактирование ядра: BLIMP_HSE_HZ (кварц) -> PLL -> BLIMP_SYSCLK_HZ.
// PLL: VCO-вход 1 МГц (M = HSE/1МГц), P = 2; N подбирается под BLIMP_SYSCLK_HZ.
// PLLQ = 9 -> ровно 48 МГц для USB OTG FS (нужно USB CDC).
// Значения — из blimp_config.h; при недостижимой частоте — Error_Handler.
void system_clock_config()
{
    constexpr uint32_t kVcoInHz = 1000000U;   // нормированный вход PLL, Гц
    constexpr uint32_t kPllP = 2U;            // делитель выхода PLL (RCC_PLLP_DIV2)
    constexpr uint32_t kApb1MaxHz = 54000000U;  // предел APB1 (STM32F722)
    constexpr uint32_t kApb2MaxHz = 108000000U; // предел APB2 (STM32F722)

    // «Грязный» старт после Go-команды ROM-DFU: приводим часы к «чистому»
    // виду до настройки PLL (см. clocks_to_hsi — почему это обязательно).
    if (!clocks_to_hsi()) {
        Error_Handler();
    }

    const uint32_t pllm = (BLIMP_HSE_HZ + kVcoInHz / 2U) / kVcoInHz;
    const uint32_t plln = static_cast<uint32_t>(
        (static_cast<uint64_t>(BLIMP_SYSCLK_HZ) * kPllP * pllm) / BLIMP_HSE_HZ);

    RCC_OscInitTypeDef osc = {};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = pllm;
    osc.PLL.PLLN = plln;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 9;  // 48 МГц для USB OTG FS (USB CDC)
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    // 216 МГц — с over-drive (иначе максимум ниже).
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    if (HAL_PWREx_EnableOverDrive() != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitTypeDef clk = {};
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 |
                    RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = apb_prescaler(BLIMP_SYSCLK_HZ, kApb1MaxHz);
    clk.APB2CLKDivider = apb_prescaler(BLIMP_SYSCLK_HZ, kApb2MaxHz);

    // Латентность flash: +30 МГц на wait state при 2.7..3.6 В (7 WS — до 216 МГц).
    const uint32_t latency = (BLIMP_SYSCLK_HZ + 29999999U) / 30000000U - 1U;
    if (latency > 7U) {
        Error_Handler();
    }
    if (HAL_RCC_ClockConfig(&clk, latency) != HAL_OK) {
        Error_Handler();
    }

    // Источник 48 МГц для USB OTG FS (CLK48, DCKCFGR2.CK48MSEL) — ЯВНО PLLQ:
    // после «грязного» старта это поле может указывать на PLLSAI загрузчика,
    // и USB PHY без 48 МГц не поднимется никогда (reset-значению поля
    // после Go доверять нельзя).
    __HAL_RCC_CLK48_CONFIG(RCC_CLK48SOURCE_PLL);

    // Стадия: тактирование поднято.
    blimp::board::led_blink(1);
}

}  // namespace blimp::board
