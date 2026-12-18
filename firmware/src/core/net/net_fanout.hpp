#pragma once

// blimpnet: fanout-транспорт — несколько интерфейсов у одного узла
// (ESP: ESP-NOW + UART; FC: UART-ESP + UART-ELRS; база: ESP-NOW + USB).
// Исходящий кадр уходит во все транспорты (flood «всем соседям»).
//
// Отражение кадра на входящий интерфейс допустимо: копии (src, seq)
// отсекаются дедупликацией роутера у соседей (docs/p2p-network.md).
// Чистое ядро: без HAL/динамики.

#include "core/net/net_transport.hpp"

namespace blimp::net {

class Fanout : public Transport {
public:
    // 4 — потолок на все случаи узла: FC (UART-ESP + UART-ELRS), база
    // (ESP-NOW + USB), запас на UART-мост/резервный интерфейс.
    static constexpr size_t kMaxIfaces = 4;

    bool add(Transport *t)
    {
        if (t == nullptr || count_ >= kMaxIfaces) {
            return false;
        }
        ifaces_[count_++] = t;
        return true;
    }

    bool transmit(const uint8_t *frame, size_t len) override
    {
        bool ok = false;
        for (size_t i = 0; i < count_; ++i) {
            ok = ifaces_[i]->transmit(frame, len) || ok;
        }
        return ok;
    }

private:
    Transport *ifaces_[kMaxIfaces] = {};
    size_t count_ = 0;
};

}  // namespace blimp::net
