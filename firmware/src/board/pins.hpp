#pragma once

// Пины периферии Mamba F722 APP (модуль board-слоя): тактирование
// GPIO-портов и конфигурация пинов по blimp_config.h. Общий helper
// gpio_clock_enable используют также board/usb_pins.cpp.

#include <cstdint>
#include <stm32f7xx_hal.h>

namespace blimp::board {

// Тактирование порта GPIO (по конфигурационным макросам порта).
void gpio_clock_enable(GPIO_TypeDef *port);

// Пины UART: TX/RX в альтернативной функции, RX с подтяжкой (idle = 1).
void uart_pins_init(GPIO_TypeDef *tx_port, uint16_t tx_pin, GPIO_TypeDef *rx_port,
                    uint16_t rx_pin, uint8_t af);

// Пины SPI IMU (SCK/MISO/MOSI — AF, CS — GPIO выход) по blimp_config.h.
void imu_spi_pins_init();

// Пины моторов (DShot ×4, GPIO выход, HIGH speed) по blimp_config.h.
void dshot_pins_init();

}  // namespace blimp::board
