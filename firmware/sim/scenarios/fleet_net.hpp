#pragma once

// In-memory blimpnet-узел для сценариев N аппаратов (B4, issue #18).
//
// Обвязка существующего net-стека (src/core/net, спецификация
// docs/p2p-network.md) для сценарного контура: роутер узла + порт на общем
// «эфире» (net::MemMedium) + журнал принятых сообщений. N узлов на одном
// MemMedium — «эфир» без железа (как ESP-NOW в реальном флоте).
//
// Чистый C++ без аллокаций: журнал приёма фиксированной ёмкости.

#include "core/net/net.hpp"

#include <cstddef>
#include <cstdint>

namespace blimp::sim::scenario {

class NetNode {
public:
    static constexpr size_t kMaxRx = 64;    // журнал принятых сообщений
    static constexpr size_t kRxDumpLen = 8; // сколько байт полезной нагрузки
                                            // копируем в журнал

    struct RxMsg {
        uint16_t src = 0;
        uint8_t type = 0;
        uint16_t seq = 0;
        size_t len = 0;
        uint8_t data[kRxDumpLen] = {};
    };

    NetNode(net::MemMedium &medium, uint16_t node_id)
        : port_(medium), router_(make_cfg(node_id), port_)
    {
        port_.bind(router_);
        router_.set_deliver(&on_rx, this);
    }

    // Отправка сообщения (семантика net::Router::send).
    uint16_t send(uint16_t dst, uint8_t type, const uint8_t *payload,
                  size_t len, bool need_ack = false)
    {
        return router_.send(dst, type, payload, len, need_ack);
    }

    // Тик таймеров ретрансмиссии/соседей (now_ms — модельное время сценария).
    void tick(uint32_t now_ms) { router_.tick(now_ms); }

    net::Router &router() { return router_; }
    const net::NetStats &stats() const { return router_.stats(); }

    // Журнал приёма: сообщения в порядке доставки (свёртка — переполнение
    // журнала молча отбрасывается, счётчик сохраняется).
    size_t rx_count() const { return rx_total_; }
    const RxMsg *rx_at(size_t i) const
    {
        return i < rx_count_ && i < kMaxRx ? &rx_[i] : nullptr;
    }
    void clear_rx()
    {
        rx_count_ = 0;
        rx_total_ = 0;
    }

private:
    static net::NetConfig make_cfg(uint16_t node_id)
    {
        net::NetConfig cfg;
        cfg.node_id = node_id;
        return cfg;
    }

    static void on_rx(void *ctx, const net::Message &msg)
    {
        NetNode *self = static_cast<NetNode *>(ctx);
        ++self->rx_total_;
        if (self->rx_count_ >= kMaxRx) {
            return;
        }
        RxMsg &rx = self->rx_[self->rx_count_++];
        rx.src = msg.src;
        rx.type = msg.type;
        rx.seq = msg.seq;
        rx.len = msg.len;
        for (size_t i = 0; i < msg.len && i < kRxDumpLen; ++i) {
            rx.data[i] = msg.data[i];
        }
    }

    net::MemPort port_;
    net::Router router_;
    RxMsg rx_[kMaxRx] = {};
    size_t rx_count_ = 0;  // записей в журнале (<= kMaxRx)
    size_t rx_total_ = 0;  // всего доставлено сообщений
};

}  // namespace blimp::sim::scenario
