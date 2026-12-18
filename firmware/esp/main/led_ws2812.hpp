#pragma once

// Минимальный драйвер WS2812-RGB (через RMT, IDF 5.x). Один пиксель:
// GRB-порядок байт, 800 кГц. Для светодиода состояния — без внешних
// зависимостей (led_strip не нужен).

#include <cstdint>

namespace blimp::node {

// Инициализация RMT-канала на GPIO. false — пин занят/ошибка.
bool ws2812_init(int gpio);

// Цвет пикселя (пишется только при изменении вызывающей стороной).
void ws2812_write(uint8_t r, uint8_t g, uint8_t b);

// Светодиод проинициализирован.
bool ws2812_ready();

}  // namespace blimp::node
