// Пины периферии Mamba F722 APP (модуль board-слоя). См. board/pins.hpp.

#include "board/pins.hpp"

#include "blimp_config.h"

namespace {

// Пин-выход (GPIO push-pull, HIGH speed) — моторы DShot.
void gpio_out_pin(GPIO_TypeDef *port, uint16_t pin)
{
    blimp::board::gpio_clock_enable(port);
    GPIO_InitTypeDef gpio = {};
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = pin;
    HAL_GPIO_Init(port, &gpio);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);  // idle LOW
}

}  // namespace

namespace blimp::board {

// Тактирование порта GPIO (по конфигурационным макросам порта).
void gpio_clock_enable(GPIO_TypeDef *port)
{
    if (port == GPIOA) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
    } else if (port == GPIOB) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    } else if (port == GPIOC) {
        __HAL_RCC_GPIOC_CLK_ENABLE();
    } else if (port == GPIOD) {
        __HAL_RCC_GPIOD_CLK_ENABLE();
    } else if (port == GPIOE) {
        __HAL_RCC_GPIOE_CLK_ENABLE();
    }
}

// Пины UART: TX/RX в альтернативной функции, RX с подтяжкой (idle = 1).
void uart_pins_init(GPIO_TypeDef *tx_port, uint16_t tx_pin, GPIO_TypeDef *rx_port,
                    uint16_t rx_pin, uint8_t af)
{
    gpio_clock_enable(tx_port);
    gpio_clock_enable(rx_port);

    GPIO_InitTypeDef gpio = {};
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = af;

    gpio.Pin = tx_pin;
    HAL_GPIO_Init(tx_port, &gpio);
    gpio.Pin = rx_pin;
    HAL_GPIO_Init(rx_port, &gpio);
}

void dshot_pins_init()
{
    gpio_out_pin(BLIMP_DSHOT_M1_PORT, BLIMP_DSHOT_M1_PIN);
    gpio_out_pin(BLIMP_DSHOT_M2_PORT, BLIMP_DSHOT_M2_PIN);
    gpio_out_pin(BLIMP_DSHOT_M3_PORT, BLIMP_DSHOT_M3_PIN);
    gpio_out_pin(BLIMP_DSHOT_M4_PORT, BLIMP_DSHOT_M4_PIN);
}

void imu_spi_pins_init()
{
    gpio_clock_enable(BLIMP_IMU_SPI_SCK_PORT);
    gpio_clock_enable(BLIMP_IMU_SPI_MISO_PORT);
    gpio_clock_enable(BLIMP_IMU_SPI_MOSI_PORT);
    gpio_clock_enable(BLIMP_IMU_SPI_CS_PORT);

    GPIO_InitTypeDef gpio = {};
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = BLIMP_IMU_SPI_AF;
    gpio.Pin = BLIMP_IMU_SPI_SCK_PIN;
    HAL_GPIO_Init(BLIMP_IMU_SPI_SCK_PORT, &gpio);
    gpio.Pin = BLIMP_IMU_SPI_MOSI_PIN;
    HAL_GPIO_Init(BLIMP_IMU_SPI_MOSI_PORT, &gpio);
    gpio.Pin = BLIMP_IMU_SPI_MISO_PIN;
    HAL_GPIO_Init(BLIMP_IMU_SPI_MISO_PORT, &gpio);

    // CS — программный, выход, idle HIGH.
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pin = BLIMP_IMU_SPI_CS_PIN;
    HAL_GPIO_Init(BLIMP_IMU_SPI_CS_PORT, &gpio);
    HAL_GPIO_WritePin(BLIMP_IMU_SPI_CS_PORT, BLIMP_IMU_SPI_CS_PIN, GPIO_PIN_SET);
}

}  // namespace blimp::board
