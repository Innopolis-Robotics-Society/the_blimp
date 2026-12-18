#pragma once

// Сторожевой таймер IWDG Mamba F722 APP (модуль board-слоя): зависание в
// любой точке -> сброс -> на следующем старте boot_diagnostics_check()
// уводит плату в DFU (см. board/boot_diag.hpp).

#include <cstdint>

namespace blimp::board {

// Запуск IWDG (таймаут ≈ BLIMP_IWDG_TIMEOUT_MS). Вызывается ПОСЛЕ
// boot_diagnostics_check(): IWDG нельзя остановить после запуска, и сценарий
// «зависание -> сброс -> выход в DFU» не должен сбивать прошивку в DFU
// посреди записи.
void watchdog_init();

// Покормить сторожевой таймер IWDG (только после ПОЛНОЙ итерации цикла:
// зависание в любой точке -> сброс -> аварийный выход в DFU).
void watchdog_kick();

}  // namespace blimp::board
