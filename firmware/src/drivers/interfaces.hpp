#pragma once

#include "core/estimator/estimator.hpp"

#include <cstddef>
#include <cstdint>

namespace blimp::drivers {

// Узкие интерфейсы драйверов. Реализации зависят от HAL,
// логика (core/) зависит только от этих интерфейсов и мокается в тестах.

// Последовательный порт (UART): ESP-мост, CRSF-телеметрия и т.п.
class UartStream {
public:
    virtual ~UartStream() = default;
    // Возвращает число реально записанных байт.
    virtual size_t write(const uint8_t *data, size_t len) = 0;
    // Возвращает число прочитанных байт (0 — буфер пуст).
    virtual size_t read(uint8_t *out, size_t cap) = 0;
};

// Инерциальный датчик (SPI).
class Imu {
public:
    virtual ~Imu() = default;
    // false — новый сэмпл недоступен.
    virtual bool sample(estimator::ImuSample &out) = 0;
};

// Силовая выходная ступень (DShot, bidirectional).
class MotorOutput {
public:
    virtual ~MotorOutput() = default;
    // values: 4 мотора, [-1, 1].
    virtual void set(const float values[4]) = 0;
};

}  // namespace blimp::drivers
