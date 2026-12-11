#pragma once

// Тактирование Mamba F722 APP (модуль board-слоя): «чистый» HSI-старт,
// PLL (HSE -> BLIMP_SYSCLK_HZ), делители APB. Внутренний API board-слоя
// (используют board_mamba_f722_app.cpp и board/dfu.cpp), наружу не выходит.

#include <cstdint>

namespace blimp::board {

// Перевод часов в «чистое» состояние: SYSCLK := HSI, PLL и HSE выключены.
// Нужно перед настройкой PLL и перед прыжком в system memory (AN2606 §4.1).
// false — часы не стабилизировались в отведённый предел ожиданий.
bool clocks_to_hsi();

// Тактирование ядра: BLIMP_HSE_HZ (кварц) -> PLL -> BLIMP_SYSCLK_HZ.
// PLLQ = 9 -> ровно 48 МГц для USB OTG FS (USB CDC). При недостижимой
// частоте — Error_Handler.
void system_clock_config();

}  // namespace blimp::board
