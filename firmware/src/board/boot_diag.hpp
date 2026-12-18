#pragma once

// Стартовая диагностика борта (карман аварий, fault-обработчики) — реализация
// в boot_diag.cpp. Основной API для main — board.hpp (diag_stage и пр.).

#include <cstdint>

namespace blimp::board {

// Проверка прошлого запуска: если он пал (fault/Error_Handler) или завис
// (IWDG) — фиксирует причину в scratch-сектор flash (слова [0..14], схема —
// в boot_diag.cpp; читается ./tools/boot_test.sh --fault). Возвращает true —
// нужен уход в ROM-bootloader (вызывающий сам прыгает: плата перечисляется
// как STM32 BOOTLOADER).
bool boot_diagnostics_check();

}  // namespace blimp::board
