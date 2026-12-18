#pragma once

// LED-индикация Mamba F722 APP (модуль board-слоя): LED0/LED1 (PC15/PC14),
// диагностические морги и стартовый маркер стадий.

#include <cstdint>

namespace blimp::board {

// Диагностическая индикация LED0 (PC15): моргает count раз — видно, на какой
// стадии инициализации находится или упала прошивка.
void led_blink(uint32_t count);

// Перекинуть состояние LED0 (heartbeat в основном цикле).
void led_toggle();

// Установить состояние LED0 (индикатор арма: горит = вооружён).
void led_set(bool on);

}  // namespace blimp::board
