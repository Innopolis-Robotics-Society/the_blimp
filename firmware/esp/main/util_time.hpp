#pragma once

// Общее время узла: монотонные миллисекунды (wraparound-safe — вычитание
// uint32 корректно через переполнение). Одна копия вместо now_ms() в каждом
// файле; совместим с контрактами tick() ядра blimpnet.

#include <cstdint>

#include "esp_timer.h"

namespace blimp::node {

inline uint32_t now_ms()
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

}  // namespace blimp::node
