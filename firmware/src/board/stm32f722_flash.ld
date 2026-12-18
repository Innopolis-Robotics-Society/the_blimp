/* Линкер-скрипт: STM32F722 (Mamba F722 APP, MCU STM32F722RET6).
 *
 * Карта памяти (сверена 2026-12-03; источники: Betaflight
 * src/link/stm32_flash_f722.ld для STM32F722RETx, RM0431):
 *   ITCM RAM   0x00000000  16K
 *   DTCM RAM   0x20000000  64K   (DMA1/DMA2 НЕ видят — не размещать буферы)
 *   SRAM1      0x20010000  176K  (AXI; здесь data/bss/стек)
 *   SRAM2      0x2003C000  16K   (AXI; в резерве)
 *   RAM заканчивается на 0x20040000!
 *
 * Историческая ловушка: ORIGIN был 0x20020000/176K -> _estack = 0x2004C000
 * (за пределами RAM): первый push уходил в несуществующую память -> BusFault
 * -> тишина (LED/USB/телеметрия молчат, в DFU не падает). Не возвращать
 * старые значения; ASSERT ниже ловит повторение.
 */

ENTRY(Reset_Handler)

_estack = ORIGIN(RAM) + LENGTH(RAM);
ASSERT(_estack <= 0x20040000, "STM32F722: _estack за пределами RAM (0x20040000)")

_Min_Heap_Size  = 0x200;
_Min_Stack_Size = 0x800;

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 384K
  RAM   (xrw) : ORIGIN = 0x20010000, LENGTH = 176K
}

SECTIONS
{
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } >FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } >FLASH

  .ARM.extab :
  {
    *(.ARM.extab* .gnu.linkonce.armextab.*)
  } >FLASH

  .ARM :
  {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } >FLASH

  .preinit_array :
  {
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } >FLASH

  .init_array :
  {
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
  } >FLASH

  .fini_array :
  {
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } >FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  . = ALIGN(4);
  .bss :
  {
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  /* Данные, переживающие программный сброс (не обнуляются startup-кодом):
   * магия входа в ROM-bootloader (src/board/board_mamba_f722_app.cpp). */
  .noinit (NOLOAD) :
  {
    . = ALIGN(4);
    *(.noinit)
    *(.noinit*)
    . = ALIGN(4);
  } >RAM

  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
