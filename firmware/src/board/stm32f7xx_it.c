/* Прерывания STM32F722: SysTick для HAL_GetTick + UART (драйвер uart_stm32). */

#include "board/diag_kind.h"

#include <stm32f7xx_hal.h>

void SysTick_Handler(void)
{
    HAL_IncTick();
}

/* UART: обработчики шлют прерывание в драйвер (src/drivers/uart_stm32.cpp),
 * который диспетчеризует его по своему экземпляру. Покрыты все UART-блоки
 * STM32F722 — конкретный блок задаётся в blimp_config.h (BLIMP_*_UART). */

extern void blimp_uart_irq(USART_TypeDef *uart);

void USART1_IRQHandler(void) { blimp_uart_irq(USART1); }
void USART2_IRQHandler(void) { blimp_uart_irq(USART2); }
void USART3_IRQHandler(void) { blimp_uart_irq(USART3); }
void UART4_IRQHandler(void) { blimp_uart_irq(UART4); }
void UART5_IRQHandler(void) { blimp_uart_irq(UART5); }
void USART6_IRQHandler(void) { blimp_uart_irq(USART6); }
void UART7_IRQHandler(void) { blimp_uart_irq(UART7); }
void UART8_IRQHandler(void) { blimp_uart_irq(UART8); }

/* USB OTG FS: в драйвер USB CDC (src/drivers/usb_cdc_stm32.cpp). */

extern void blimp_usb_irq(void);

void OTG_FS_IRQHandler(void) { blimp_usb_irq(); }

/* Fault-исключения -> аварийный самодиагноз (board): регистры сбоя + PC
 * виновной инструкции в scratch-сектор flash + уход в DFU; kind кодируется
 * моргами LED0. Обработчики naked: PC лежит в кадре исключения по смещению
 * 24 (R0-R3, R12, LR, PC, xPSR) — передаётся в blimp_fault для кармана. */
void Error_Handler(void);
void blimp_fault(uint32_t kind, uint32_t stacked_pc, uint32_t stacked_lr);

/* Fault-обработчики — naked: PC виновника и LR из кадра исключения
 * (R0-R3, R12, LR, PC, xPSR — LR по смещению 20, PC — 24) уходят в
 * blimp_fault для кармана диагностики (см. board.hpp). */
#define BLIMP_FAULT_HANDLER(name, kind_lit)   \
    __attribute__((naked)) void name(void)    \
    {                                         \
        __asm volatile("movs r0, " kind_lit "\n" \
                       "ldr r1, [sp, #24]\n"  \
                       "ldr r2, [sp, #20]\n"  \
                       "b blimp_fault\n");    \
    }

// Строковая константа для asm: kind должен раскрываться в число без суффиксов
// (см. diag_kind.h).
#define BLIMP_STR2(x) #x
#define BLIMP_STR(x) BLIMP_STR2(x)

BLIMP_FAULT_HANDLER(HardFault_Handler, BLIMP_STR(BLIMP_FAULT_HARDFAULT))
BLIMP_FAULT_HANDLER(MemManage_Handler, BLIMP_STR(BLIMP_FAULT_MEMMANAGE))
BLIMP_FAULT_HANDLER(BusFault_Handler, BLIMP_STR(BLIMP_FAULT_BUSFAULT))
BLIMP_FAULT_HANDLER(UsageFault_Handler, BLIMP_STR(BLIMP_FAULT_USAGEFAULT))
