// Переход в ROM-bootloader (USB DFU) — модуль board-слоя. См. board/dfu.hpp.

#include "board/dfu.hpp"

#include "board/clocks.hpp"

#include <stm32f7xx_hal.h>

namespace {

// Магия «после сброса — в ROM-bootloader (USB DFU)». Живёт в .noinit
// (см. stm32f722_flash.ld): не обнуляется startup-кодом и переживает
// NVIC_SystemReset. Два слова с инверсией — от случайного совпадения
// в RAM после включения питания.
//
// Статическое состояние модуля (раньше — общее для секций одного файла):
// пишется в dfu_boot_request() (reboot_to_bootloader), читается/сбрасывается
// в dfu_boot_take() (init). Обмен между модулями — только через этот API.
__attribute__((section(".noinit"))) volatile uint32_t g_boot_magic_a;
__attribute__((section(".noinit"))) volatile uint32_t g_boot_magic_b;

constexpr uint32_t kBootMagicA = 0x424C4944UL;  // "BLID"
constexpr uint32_t kBootMagicB = ~kBootMagicA;

// Системная память STM32F722 (ROM-bootloader, AN2606): вектор стека и
// вектор сброса. Как в Betaflight system_stm32f7xx.c для F7.
constexpr uint32_t kSysMemBase = 0x1FF00000UL;

}  // namespace

namespace blimp::board {

// Переход в ROM-bootloader (USB DFU): MSP из вектора стека системной памяти,
// прыжок на вектор сброса. Вызывается на «чистом» МК (только после сброса,
// до инициализации периферии).
[[noreturn]] void jump_to_system_bootloader()
{
    __disable_irq();
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;  // снять отложенное SysTick-прерывание

    // NVIC — как после сброса: все источники замаскированы, отложенные сняты.
    // Загрузчик сам включит свои прерывания (USB).
    for (uint32_t i = 0; i < 8U; ++i) {
        NVIC->ICER[i] = 0xFFFFFFFFU;
        NVIC->ICPR[i] = 0xFFFFFFFFU;
    }

    // Наш USB — в reset-состоянии: pull-up/периферия не должны мешать
    // перечислению ROM-загрузчика (AN2606: загрузчик поднимает USB сам).
    __HAL_RCC_USB_OTG_FS_FORCE_RESET();
    __HAL_RCC_USB_OTG_FS_RELEASE_RESET();

    // Часы — к состоянию сброса (AN2606 §4.1): SYSCLK=HSI, PLL/HSE выключены.
    (void)clocks_to_hsi();

    // Векторник — на загрузчик (его таблица векторов — на базе system memory).
    // ВАЖНО: у F722 НЕТ программного remap 0x00000000 (как у F4,
    // SYSCFG_MEMRMP.MEM_MODE) — после старта из флеша нулевой адрес алиасит
    // НАШУ флеш, и прерывания загрузчика (USB!) уходили бы в нашу векторную
    // таблицу: ROM-DFU не перечислялся («Unknown USB Device»). Поэтому VTOR
    // обязан указывать на system memory.
    SCB->VTOR = kSysMemBase;
    __DSB();
    __ISB();

    const uint32_t sp = *reinterpret_cast<const uint32_t *>(kSysMemBase);
    const uint32_t rv = *reinterpret_cast<const uint32_t *>(kSysMemBase + 4U);
    __set_MSP(sp);
    // PRIMASK=0 — как после сброса: загрузчик работает на прерываниях (USB),
    // с маской прерываний его перечисление умирало на первом же запросе.
    __enable_irq();
    reinterpret_cast<void (*)()>(rv)();
    while (true) {
    }
}

void dfu_boot_request()
{
    g_boot_magic_a = kBootMagicA;
    g_boot_magic_b = kBootMagicB;
}

bool dfu_boot_take()
{
    if (g_boot_magic_a == kBootMagicA && g_boot_magic_b == kBootMagicB) {
        g_boot_magic_a = 0;
        g_boot_magic_b = 0;
        return true;
    }
    return false;
}

}  // namespace blimp::board
