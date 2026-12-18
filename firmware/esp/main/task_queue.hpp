#pragma once

// SPSC-очередь (single-producer / single-consumer): производитель — WiFi/UART-
// задача (deliver-колбэки ядра), потребитель — рабочая задача модуля.
// Общий для rpc/ota: один шаблон вместо дублей кольца с portMUX в каждом.

#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

namespace blimp::node {

template <typename T, size_t N>
class TaskQueue {
public:
    // Положить (из производителя). false — очередь полна (вызывающий решает,
    // чем это грозит: для ota итоговую целостность проверяет crc32).
    bool push(const T &item)
    {
        portENTER_CRITICAL(&mux_);
        const uint8_t next = static_cast<uint8_t>((head_ + 1) % N);
        bool ok = false;
        if (next != tail_) {
            items_[head_] = item;
            head_ = next;
            ok = true;
        }
        portEXIT_CRITICAL(&mux_);
        return ok;
    }

    // Достать (из потребителя). false — пусто.
    bool pop(T &out)
    {
        portENTER_CRITICAL(&mux_);
        bool ok = false;
        if (tail_ != head_) {
            out = items_[tail_];
            tail_ = static_cast<uint8_t>((tail_ + 1) % N);
            ok = true;
        }
        portEXIT_CRITICAL(&mux_);
        return ok;
    }

private:
    T items_[N] = {};
    uint8_t head_ = 0;  // запись (производитель)
    uint8_t tail_ = 0;  // чтение (потребитель)
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

}  // namespace blimp::node
