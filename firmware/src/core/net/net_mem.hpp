#pragma once

// blimpnet: in-memory транспорт для тестов и SITL (без железа).
// Спецификация: docs/p2p-network.md.
//
// MemMedium — общий «эфир» с очередью кадров (2 порта = point-to-point UART,
// больше = broadcast-среда как ESP-NOW). Кадры доставляются пошагово при
// pump(): за вызов — один «такт эфира» (форвардинги попадают в следующий).
// drop_next(n) моделирует потери первых n кадров.

#include "core/net/net_router.hpp"

namespace blimp::net {

class MemPort;

class MemMedium {
public:
    static constexpr size_t kMaxPorts = 6;
    static constexpr size_t kQueueLen = 64;

    // Подключает порт к эфиру (после запуска не менять топологию).
    bool attach(MemPort *port);

    // Кладёт кадр в очередь (отправитель — from). false: очередь полна или
    // кадр «потерян» (см. drop_next).
    bool enqueue(MemPort *from, const uint8_t *frame, size_t len);

    // Раздаёт накопленное всем портам, кроме отправителя. Возвращает число
    // доставленных копий. Кадры, порождённые при доставке (форвардинг/ACK),
    // обрабатываются следующим pump().
    size_t pump();

    // Сколько кадров ждут доставки.
    size_t queued() const { return count_; }

    // Модель потерь: бросить ближайшие n принятых enqueue() кадров.
    void drop_next(unsigned n) { drop_next_ = n; }

private:
    struct Packet {
        MemPort *from = nullptr;
        uint8_t len = 0;
        uint8_t data[kMaxFrameLen] = {};
    };

    Packet queue_[kQueueLen];
    size_t head_ = 0;
    size_t count_ = 0;
    MemPort *ports_[kMaxPorts] = {};
    size_t port_count_ = 0;
    unsigned drop_next_ = 0;
};

// Порт узла: один физический интерфейс (UART / ESP-NOW / UDP).
class MemPort : public Transport {
public:
    explicit MemPort(MemMedium &medium) : medium_(&medium) { medium_->attach(this); }

    // Кадр из ядра -> эфир.
    bool transmit(const uint8_t *frame, size_t len) override
    {
        return medium_->enqueue(this, frame, len);
    }

    // Привязка роутера: входящие кадры эфира -> r.on_frame().
    void bind(Router &r) { router_ = &r; }

    // Доставка кадра из эфира (вызывает MemMedium::pump).
    void deliver(const uint8_t *frame, size_t len)
    {
        if (router_ != nullptr) {
            router_->on_frame(frame, len);
        }
    }

private:
    friend class MemMedium;

    MemMedium *medium_;
    Router *router_ = nullptr;
};

// Несколько интерфейсов у одного узла: исходящий кадр уходит во все эфиры
// (flood «всем соседям»).
class MemFanout : public Transport {
public:
    static constexpr size_t kMaxIfaces = 4;

    bool add(MemPort *port)
    {
        if (port == nullptr || count_ >= kMaxIfaces) {
            return false;
        }
        ports_[count_++] = port;
        return true;
    }

    bool transmit(const uint8_t *frame, size_t len) override
    {
        bool ok = false;
        for (size_t i = 0; i < count_; ++i) {
            ok = ports_[i]->transmit(frame, len) || ok;
        }
        return ok;
    }

private:
    MemPort *ports_[kMaxIfaces] = {};
    size_t count_ = 0;
};

inline bool MemMedium::attach(MemPort *port)
{
    if (port == nullptr || port_count_ >= kMaxPorts) {
        return false;
    }
    ports_[port_count_++] = port;
    return true;
}

inline bool MemMedium::enqueue(MemPort *from, const uint8_t *frame, size_t len)
{
    if (frame == nullptr || len == 0 || len > kMaxFrameLen) {
        return false;
    }
    if (drop_next_ > 0) {
        --drop_next_;
        return true;  // «отправлен», но потерян
    }
    if (count_ >= kQueueLen) {
        return false;
    }
    Packet &p = queue_[(head_ + count_) % kQueueLen];
    p.from = from;
    p.len = static_cast<uint8_t>(len);
    for (size_t i = 0; i < len; ++i) {
        p.data[i] = frame[i];
    }
    ++count_;
    return true;
}

inline size_t MemMedium::pump()
{
    const size_t batch = count_;
    size_t delivered = 0;
    for (size_t i = 0; i < batch; ++i) {
        const Packet p = queue_[head_];  // копия: очередь живёт при доставке
        head_ = (head_ + 1) % kQueueLen;
        --count_;
        for (size_t k = 0; k < port_count_; ++k) {
            if (ports_[k] != p.from) {
                ports_[k]->deliver(p.data, p.len);
                ++delivered;
            }
        }
    }
    return delivered;
}

}  // namespace blimp::net
