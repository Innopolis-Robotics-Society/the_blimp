#pragma once

// Board Support: Mamba F722 APP (STM32F722) — публичный API board-слоя
// (для main.cpp и драйверов). Реализация разложена на модули (src/board/):
//   board/clocks.*     — тактирование (PLL/HSE, «чистый» HSI-старт)
//   board/pins.*       — пины периферии (UART/SPI/DShot/GPIO)
//   board/usb_pins.*   — пины USB OTG FS
//   board/dfu.*        — переход в ROM-bootloader (USB DFU)
//   board/led.*        — LED-индикация
//   board/watchdog.*   — сторожевой таймер IWDG
//   board/boot_diag.*  — стартовая диагностика, карман аварий

#include <cstdint>

#include "board/led.hpp"
#include "board/pins.hpp"
#include "board/watchdog.hpp"

namespace blimp::board {

// Тактирование, пины и базовая инициализация платы Mamba F722 APP.
//
// Если до сброса был запрошен вход в bootloader (reboot_to_bootloader) —
// init() сам перепрыгивает в системный ROM-bootloader (USB DFU) и не
// возвращается. Вызывать ПЕРВЫМ до любой другой инициализации.
void init();

// Мгновенный программный сброс (NVIC_SystemReset).
[[noreturn]] void reboot();

// Программный вход в системный bootloader STM32 (USB DFU) без кнопок:
// ставит флаг-магию (живёт в .noinit, переживает сброс) и сбрасывает МК.
// После сброса init() видит магию и прыгает в ROM-bootloader; далее —
// dfu-util (см. tools/flash.sh).
[[noreturn]] void reboot_to_bootloader();

// Маркер стадии выполнения (диагностика зависаний): пишется в .noinit,
// после сброса по IWDG попадает в scratch-сектор flash (см. boot_test.sh).
// Коды: 10 — цикл стартует, 11 — начало итерации, 12 — перед телеметрией,
// 13 — после radio write, 14 — итерация завершена.
void diag_stage(uint32_t stage);

// Диагностика USB-стека (.noinit; заполняется драйвером usb_cdc_stm32):
//   [0] магия 0x55534201 (пишется в UsbCdc::init — без неё данные мусор)
//   [1] счётчики (байты, насыщающиеся до 255): IRQ / SETUP / DataIn / DataOut
//   [2] счётчики (байты): Reset(ENUMDNE) / Stall EP0 / — / —
//   [3] последний GINTSTS на входе в OTG_FS_IRQHandler, [4] GINTMSK
// При каждом старте копируется в scratch-сектор (boot_test.sh --fault).
extern volatile uint32_t g_usb_diag[5];

}  // namespace blimp::board
