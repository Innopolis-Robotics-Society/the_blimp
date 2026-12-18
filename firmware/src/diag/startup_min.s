/* Минимальный стартовый код для диагностики БЕЗ HAL/libc:
 * только стек, обнуление .bss, вызов main. Ничего не может зависнуть,
 * кроме самого main. Если и это не мигает — проблема в прошивке/загрузке. */

  .syntax unified
  .cpu cortex-m7
  .thumb

  .global g_pfnVectors
  .section .isr_vector, "a", %progbits
  .type g_pfnVectors, %object
g_pfnVectors:
  .word _estack
  .word Reset_Handler
  .word NMI_Handler
  .word HardFault_Handler
  .space 400            /* остальные векторы не используются */
  .size g_pfnVectors, .-g_pfnVectors

  .section .text.Reset_Handler
  .weak Reset_Handler
  .type Reset_Handler, %function
Reset_Handler:
  ldr sp, =_estack

  /* обнуление .bss */
  ldr r0, =_sbss
  ldr r1, =_ebss
  movs r2, #0
  b 2f
1:
  str r2, [r0], #4
2:
  cmp r0, r1
  bcc 1b

  bl main
3:
  b 3b

  .weak NMI_Handler
  .thumb_set NMI_Handler, Reset_Handler
  .weak HardFault_Handler
  .thumb_set HardFault_Handler, Reset_Handler
