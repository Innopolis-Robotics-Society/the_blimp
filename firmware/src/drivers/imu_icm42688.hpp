#pragma once

// IMU ICM-42688-P (SPI1) — гироскоп + акселерометр для estimator::predict.
//
// Железо: Mamba F722 APP (MAMBAF722_2022B) — ICM42688P на SPI1 (SCK PA5,
// MISO PA6, MOSI PA7, CS PA4; EXTI PC4 — data ready, здесь не используется:
// опрос по тику суперцикла). Пины — board::imu_spi_pins_init() (blimp_config.h).
//
// Оси приводятся к корпусу (x — вперёд, y — вправо, z — вниз, как в
// estimator::ImuSample) с учётом ориентации датчика на плате:
// Betaflight GYRO_1_ALIGN = ALIGN_CW270_DEG (см. BLIMP_IMU_ALIGN_CW_DEG).
//
// Регистры/последовательность инициализации сверены с референсным драйвером
// Betaflight `accgyro_spi_icm426xx.c` (санкционированное сравнение по AGENTS).

#include "core/estimator/estimator.hpp"

#include <stm32f7xx_hal.h>

namespace blimp::drivers {

class Icm42688 {
public:
    // Поднимает SPI и настраивает датчик (режим SPI определяется по WHO_AM_I).
    // false — датчик не отвечает/ошибка шины (не фатально: работаем без IMU).
    bool init();

    // Один сэмпл: гироскоп (рад/с) и акселерометр (м/с²), оси корпуса.
    bool read(estimator::ImuSample &out);

private:
    void spi_config(uint32_t polarity, uint32_t phase);
    bool write_reg(uint8_t reg, uint8_t val);
    bool read_regs(uint8_t reg, uint8_t *buf, uint8_t len);
    uint8_t read_reg(uint8_t reg);
    void cs(bool select);

    SPI_HandleTypeDef spi_ = {};
    bool ready_ = false;
};

}  // namespace blimp::drivers
