// Сторожевой таймер IWDG Mamba F722 APP (модуль board-слоя). См. board/watchdog.hpp.

#include "board/watchdog.hpp"

#include "blimp_config.h"

#include <stm32f7xx_hal.h>

namespace blimp::board {

// ---- Сторожевой таймер + аварийный выход в DFU при зависании ----
// IWDG нельзя остановить после запуска, поэтому watchdog_init() вызывается
// ПОСЛЕ boot_diagnostics_check(): сценарий «зависание -> сброс -> выход в DFU»
// проходит без сторожевого таймера и не сбивает прошивку в DFU посреди записи.
// Таймаут ≈10 с (было 5): старт при -O0 (медленные busy-wait-морги + init +
// IRQ перечисления USB) укладывался в 5 с на грани — сторожевой таймер
// срабатывал ПОСРЕДИ СТАРТА (все карманы показывали «стадия 8» — второй
// led_blink), а не при реальном зависании.
void watchdog_init()
{
    IWDG->KR = 0xCCCCU;  // старт (дальше IWDG не остановить до сброса)
    IWDG->KR = 0x5555U;  // доступ к PR/RLR
    IWDG->PR = 6U;  // делитель /256: LSI 32 кГц / 256 = 125 Гц
    // Таймаут — ручка конфигурации (BLIMP_IWDG_TIMEOUT_MS): 125 Гц после /256.
    IWDG->RLR = static_cast<uint32_t>((BLIMP_IWDG_TIMEOUT_MS * 125ULL) / 1000ULL);
    IWDG->KR = 0xAAAAU;  // перезагрузка счётчика
    while (IWDG->SR != 0U) {
    }
}

void watchdog_kick()
{
    IWDG->KR = 0xAAAAU;
}

}  // namespace blimp::board
