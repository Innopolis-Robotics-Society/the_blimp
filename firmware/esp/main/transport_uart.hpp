#pragma once

// blimpnet: транспорт UART (связь ESP-узла с FC) — байтовый поток.
// Кадры собираются ядром (Router::on_bytes); транспорт только двигает байты.

#include <cstddef>
#include <cstdint>

#include "core/net/net_transport.hpp"

namespace blimp::node {

class UartTransport : public blimp::net::Transport {
public:
    // Колбэк принятых байтов (вызывается из задачи-читателя UART).
    using RxHandler = void (*)(void *ctx, const uint8_t *bytes, size_t len);

    // Установка драйвера UART и задачи-читателя; false — ошибка.
    bool init(int tx_pin, int rx_pin, int baud, RxHandler on_bytes, void *ctx);

    // Кадр в UART (blimpnet::Transport). false — драйвер не готов/переполнен.
    bool transmit(const uint8_t *frame, size_t len) override;

    struct Stats {
        uint32_t tx_bytes = 0;
        uint32_t tx_fail = 0;
        uint32_t rx_bytes = 0;
    };

    Stats stats() const { return stats_; }

private:
    static void reader_task(void *arg);

    RxHandler on_bytes_ = nullptr;
    void *ctx_ = nullptr;
    Stats stats_;
};

}  // namespace blimp::node
