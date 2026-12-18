#pragma once

// Переход в ROM-bootloader (USB DFU) — модуль board-слоя: прыжок в system
// memory и «магия» отложенного входа (.noinit, переживает NVIC_SystemReset).
// Внутренний API board-слоя; наружу — board::reboot_to_bootloader (board.hpp).

#include <cstdint>

namespace blimp::board {

// Переход в ROM-bootloader (USB DFU): MSP из вектора стека системной памяти,
// прыжок на вектор сброса. Вызывается на «чистом» МК (только после сброса,
// до инициализации периферии).
[[noreturn]] void jump_to_system_bootloader();

// Запросить отложенный вход в DFU: пишет магию (.noinit), после сброса
// init() видит её и уходит в ROM-bootloader (см. reboot_to_bootloader).
void dfu_boot_request();

// Проверить магию отложенного входа в DFU; если была — сбросить её
// (одноразовая) и вернуть true.
bool dfu_boot_take();

}  // namespace blimp::board
