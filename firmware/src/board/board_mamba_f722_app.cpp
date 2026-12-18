// Board Support: Mamba F722 APP (STM32F722) — оркестрация board-слоя:
// init() (последовательность инициализации платы) и сброс (reboot /
// reboot_to_bootloader). Публичный API — board/board.hpp.
//
// Реализация разложена на модули (src/board/):
//   board/clocks.*     — тактирование (PLL/HSE, «чистый» HSI-старт)
//   board/pins.*       — пины периферии (UART/SPI/DShot/GPIO)
//   board/usb_pins.*   — пины USB OTG FS
//   board/dfu.*        — переход в ROM-bootloader (USB DFU)
//   board/led.*        — LED-индикация
//   board/watchdog.*   — сторожевой таймер IWDG
//   board/boot_diag.*  — стартовая диагностика, карман аварий
//
// Драйверы периферии — в src/drivers/.
// Все назначения (UART/SPI/таймеры/пины/частоты) — в src/blimp_config.h.

#include "board/board.hpp"

#include "board/boot_diag.hpp"
#include "board/clocks.hpp"
#include "board/dfu.hpp"
#include "board/pins.hpp"
#include "board/usb_pins.hpp"
#include "board/watchdog.hpp"
#include "blimp_config.h"

#include <stm32f7xx_hal.h>

namespace blimp::board {

void init()
{
    // Гигиена «грязного» старта (AN3156 §5.5, прим. 2): ROM-загрузчик при Go
    // оставляет ВИСЯЩИЕ USB-прерывания, свой NVIC и ЖИВОЕ USB-ядро (хост
    // продолжает опрашивать!): внутренний DMA/FIFO ядра шумит на AHB ПОСРЕДИ
    // наших флеш-операций — шинная ошибка (IMPRECISERR -> HardFault; стабильно
    // ловилось в scratch_write на Go-стартах). Маскируем NVIC и СБРАСЫВАЕМ
    // USB-ядро ПЕРВЫМ ДЕЛОМ — до любых инициализаций и flash-записей.
    for (uint32_t i = 0; i < 8U; ++i) {
        NVIC->ICER[i] = 0xFFFFFFFFU;
        NVIC->ICPR[i] = 0xFFFFFFFFU;
    }
    __HAL_RCC_USB_OTG_FS_CLK_ENABLE();
    __HAL_RCC_USB_OTG_FS_FORCE_RESET();
    __HAL_RCC_USB_OTG_FS_RELEASE_RESET();

    // MPU — ВЫКЛЮЧИТЬ: ROM-загрузчик мог оставить защитные области (например,
    // на флеш/регистры как «device» — нарушение даёт ровно BusFault/IMPRECISERR,
    // а не MemManage). У нас MPU не используется.
    MPU->CTRL = 0;
    __DSB();
    __ISB();

    // Аварийная диагностика прошлого запуска (fault/тактирование/зависание) —
    // ДО всего, что может зависнуть; до watchdog_init() (см. boot_diagnostics_check).
    // HAL_Init — ДО диагностики: HAL_FLASH* ждёт завершения по HAL_GetTick.
    HAL_Init();

    // Маркеры стадий — ПОСЛЕ неё: карман должен нести стадию ПРОШЛОГО запуска.
    if (boot_diagnostics_check()) {
        jump_to_system_bootloader();  // аварийный уход в DFU (см. boot_diag.hpp)
    }
    diag_stage(1);

    // Диагностика: если увидели моргание — дошли до инициализации платы.
    led_blink(1);
    diag_stage(2);

    // Отложенный вход в DFU (запрошен до прошлого сброса): прыгаем до HAL_Init.
    if (dfu_boot_take()) {
        jump_to_system_bootloader();
    }

    diag_stage(3);
    system_clock_config();
    diag_stage(4);

    // Сторожевой таймер: зависание в любой точке далее -> сброс по IWDG ->
    // на следующем старте boot_diagnostics_check() уводит плату в DFU.
    watchdog_init();

    // Пины UART: радиолинк ELRS (MAVLink-режим) и ESP-мост (UWB).
    uart_pins_init(BLIMP_RADIO_UART_TX_PORT, BLIMP_RADIO_UART_TX_PIN,
                   BLIMP_RADIO_UART_RX_PORT, BLIMP_RADIO_UART_RX_PIN,
                   BLIMP_RADIO_UART_AF);
    uart_pins_init(BLIMP_ESP_UART_TX_PORT, BLIMP_ESP_UART_TX_PIN,
                   BLIMP_ESP_UART_RX_PORT, BLIMP_ESP_UART_RX_PIN,
                   BLIMP_ESP_UART_AF);

    // USB OTG FS: DM/DP в AF, без подтяжек (такты и периферия — в драйвере
    // usb_cdc_stm32).
    usb_pins_init(BLIMP_USB_DM_PORT, BLIMP_USB_DM_PIN, BLIMP_USB_DP_PORT,
                  BLIMP_USB_DP_PIN, BLIMP_USB_AF);

    // SPI IMU: пины (тактирование периферии — в драйвере imu_icm42688).
    imu_spi_pins_init();

    // Моторы DShot ×4 (драйвер — drivers/dshot_stm32).
    dshot_pins_init();

    // TODO: включить тактирование и сконфигурировать пины по blimp_config.h:
    //   BLIMP_BATT_ADC_* (батарея).

    // Стадия: пины готовы.
    led_blink(1);
}

void reboot()
{
    __disable_irq();
    NVIC_SystemReset();
    while (true) {
    }
}

void reboot_to_bootloader()
{
    dfu_boot_request();
    __DSB();
    reboot();
}

}  // namespace blimp::board
