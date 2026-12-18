#pragma once

// Коды аварий диагностики — единый источник для всех потребителей:
//   - stm32f7xx_it.c (код уходит в аргументе blimp_fault);
//   - boot_diag.cpp (blinks по kind, Error_Handler);
//   - tools/boot_test.sh (расшифровка кармана, словарь names — держать в синхроне!).
//
// Значения — обычные целые (без суффиксов), т.к. они же вставляются в
// ассемблерную строку fault-обработчиков (см. BLIMP_FAULT_HANDLER).

// Классы fault-исключений (kind = номер исключения Cortex-M).
#define BLIMP_FAULT_HARDFAULT 1
#define BLIMP_FAULT_MEMMANAGE 2
#define BLIMP_FAULT_BUSFAULT 3
#define BLIMP_FAULT_USAGEFAULT 4

// Не fault-исключения: фиксируются тем же карманом.
#define BLIMP_FAULT_CLOCK 0xF0  // Error_Handler: тактирование/фатальная ошибка
#define BLIMP_FAULT_HANG 0xFF   // зависание (сброс сторожевым таймером)
