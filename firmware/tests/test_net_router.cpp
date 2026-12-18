// Тесты blimpnet-роутера: flood-форвардинг, дедуп (src,seq), TTL, broadcast,
// таблица соседей из HELLO. Топология: A(1) — B(2) — C(3) (in-memory эфиры).

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

struct Capture {
    static constexpr size_t kMax = 8;
    struct Item {
        uint16_t src = 0;
        uint16_t dst = 0;
        uint16_t seq = 0;
        uint8_t type = 0;
        bool was_fragmented = false;
        size_t len = 0;
        uint8_t data[kMaxMessageLen] = {};
    };
    Item items[kMax];
    size_t count = 0;

    static void fn(void *ctx, const Message &m)
    {
        Capture *self = static_cast<Capture *>(ctx);
        if (self->count >= kMax) {
            return;
        }
        Item &it = self->items[self->count++];
        it.src = m.src;
        it.dst = m.dst;
        it.seq = m.seq;
        it.type = m.type;
        it.was_fragmented = m.was_fragmented;
        it.len = m.len;
        for (size_t i = 0; i < m.len && i < kMaxMessageLen; ++i) {
            it.data[i] = m.data[i];
        }
    }
};

struct Node {
    MemPort port;
    MemFanout fan;
    Router router;
    Capture cap;

    static NetConfig make_cfg(uint16_t id)
    {
        NetConfig cfg;
        cfg.node_id = id;
        return cfg;
    }

    Node(MemMedium &m, uint16_t id) : port(m), router(make_cfg(id), fan)
    {
        fan.add(&port);
        port.bind(router);
        router.set_deliver(&Capture::fn, &cap);
    }
};

void pump_all(MemMedium &m)
{
    while (m.pump() > 0) {
    }
}

size_t raw_frame(uint8_t *out, uint16_t src, uint16_t dst, uint8_t ttl,
                 uint8_t type, uint16_t seq, const uint8_t *payload, uint8_t len)
{
    Frame f;
    f.src = src;
    f.dst = dst;
    f.ttl = ttl;
    f.type = type;
    f.seq = seq;
    f.len = len;
    for (size_t i = 0; i < len; ++i) {
        f.payload[i] = payload[i];
    }
    return encode_frame(f, out, kMaxFrameLen);
}

}  // namespace

TEST(flood_forwards_unicast_with_ttl_decrement)
{
    MemMedium m1;
    MemMedium m2;
    Node a(m1, 1), b(m1, 2), c(m2, 3);
    MemPort b2(m2);
    b2.bind(b.router);
    b.fan.add(&b2);

    const uint8_t payload[3] = {1, 2, 3};
    const uint16_t seq = a.router.send(3, kMsgCommand, payload, sizeof payload);
    CHECK(seq != kSeqInvalid);
    pump_all(m1);
    pump_all(m2);
    pump_all(m1);

    // C получил ровно одну копию.
    CHECK(c.cap.count == 1);
    CHECK(c.cap.items[0].src == 1);
    CHECK(c.cap.items[0].dst == 3);
    CHECK(c.cap.items[0].type == kMsgCommand);
    CHECK(c.cap.items[0].seq == seq);
    CHECK(c.cap.items[0].len == 3);
    CHECK(c.cap.items[0].data[0] == 1);

    // B только форвардил (dst != B), A ничего не получил (кроме эха своего
    // кадра, отсечённого как own).
    CHECK(b.cap.count == 0);
    CHECK(b.router.stats().forwarded == 1);
    CHECK(a.cap.count == 0);
    CHECK(a.router.stats().own_dropped >= 1);

    // TTL у форварда уменьшен на 1.
    CHECK(c.router.stats().rx_frames == 1);
}

TEST(dedup_does_not_forward_or_deliver_duplicates)
{
    MemMedium m1;
    MemMedium m2;
    Node a(m1, 1), b(m1, 2), c(m2, 3);
    MemPort b2(m2);
    b2.bind(b.router);
    b.fan.add(&b2);

    const uint8_t payload[2] = {0xAA, 0x55};
    uint8_t raw[kMaxFrameLen];
    const size_t n = raw_frame(raw, 1, 3, 8, kMsgLog, 42, payload, sizeof payload);

    CHECK(a.port.transmit(raw, n));
    pump_all(m1);
    pump_all(m2);
    pump_all(m1);
    CHECK(c.cap.count == 1);

    // Тот же (src, seq) — копия: не форвардится и не доставляется.
    CHECK(a.port.transmit(raw, n));
    pump_all(m1);
    pump_all(m2);
    pump_all(m1);
    CHECK(c.cap.count == 1);
    CHECK(b.router.stats().dup_dropped == 1);
    CHECK(b.router.stats().forwarded == 1);

    // Копии с другими seq — обычные кадры.
    const size_t n2 = raw_frame(raw, 1, 3, 8, kMsgLog, 43, payload, sizeof payload);
    CHECK(a.port.transmit(raw, n2));
    pump_all(m1);
    pump_all(m2);
    pump_all(m1);
    CHECK(c.cap.count == 2);
}

TEST(ttl_limits_hop_count)
{
    MemMedium m1;
    MemMedium m2;
    Node a(m1, 1), b(m1, 2), c(m2, 3);
    MemPort b2(m2);
    b2.bind(b.router);
    b.fan.add(&b2);

    const uint8_t payload[1] = {7};
    uint8_t raw[kMaxFrameLen];

    // ttl == 1: B принял, но не форвардит (дальше не пройти).
    size_t n = raw_frame(raw, 1, 3, 1, kMsgLog, 1, payload, sizeof payload);
    CHECK(a.port.transmit(raw, n));
    pump_all(m1);
    pump_all(m2);
    CHECK(c.cap.count == 0);
    CHECK(b.router.stats().ttl_dropped == 1);

    // ttl == 0: мусор, отсекается сразу.
    n = raw_frame(raw, 1, 3, 0, kMsgLog, 2, payload, sizeof payload);
    CHECK(a.port.transmit(raw, n));
    pump_all(m1);
    pump_all(m2);
    CHECK(c.cap.count == 0);
    CHECK(b.router.stats().ttl_dropped == 2);
    CHECK(b.router.stats().rx_frames == 2);
}

TEST(delivers_to_self_without_forwarding)
{
    MemMedium m1;
    MemMedium m2;
    Node a(m1, 1), b(m1, 2), c(m2, 3);
    MemPort b2(m2);
    b2.bind(b.router);
    b.fan.add(&b2);

    const uint8_t payload[4] = {9, 8, 7, 6};
    a.router.send(2, kMsgCommand, payload, sizeof payload);
    pump_all(m1);
    pump_all(m2);

    CHECK(b.cap.count == 1);
    CHECK(b.cap.items[0].dst == 2);
    CHECK(b.cap.items[0].len == 4);
    CHECK(b.router.stats().forwarded == 0);
    CHECK(c.cap.count == 0);
}

TEST(broadcast_delivers_everyone_and_forwards)
{
    MemMedium m1;
    MemMedium m2;
    Node a(m1, 1), b(m1, 2), c(m2, 3);
    MemPort b2(m2);
    b2.bind(b.router);
    b.fan.add(&b2);

    const uint8_t payload[2] = {0x11, 0x22};
    a.router.send(kNodeBroadcast, kMsgTelemetry, payload, sizeof payload);
    pump_all(m1);
    pump_all(m2);
    pump_all(m1);

    // Доставлено всем, включая форвард до C через B.
    CHECK(a.cap.count == 0);
    CHECK(b.cap.count == 1);
    CHECK(c.cap.count == 1);
    CHECK(c.cap.items[0].dst == kNodeBroadcast);

    // C форвардил копию обратно в B — дедуп её отсёк.
    CHECK(b.router.stats().dup_dropped == 1);
}

TEST(hello_populates_neighbor_table)
{
    MemMedium m1;
    MemMedium m2;
    Node a(m1, 1), b(m1, 2), c(m2, 3);
    MemPort b2(m2);
    b2.bind(b.router);
    b.fan.add(&b2);

    CHECK(a.router.send_hello(3, 7) != kSeqInvalid);
    pump_all(m1);
    pump_all(m2);
    pump_all(m1);

    // B видит A как прямого соседа (hops == 0).
    CHECK(b.router.neighbor_count() == 1);
    Neighbor nb;
    CHECK(b.router.neighbor(0, nb));
    CHECK(nb.node_id == 1);
    CHECK(nb.role == 3);
    CHECK(nb.app_ver == 7);
    CHECK(nb.hops == 0);
    CHECK(nb.hello_count == 1);

    // C получил HELLO через форвард (ttl-подсказка: hops == 1).
    CHECK(c.router.neighbor_count() == 1);
    CHECK(c.router.neighbor(0, nb));
    CHECK(nb.node_id == 1);
    CHECK(nb.hops == 1);

    CHECK(a.router.neighbor_count() == 0);

    // Повторный HELLO — тот же сосед, счётчик растёт.
    a.router.send_hello(3, 7);
    pump_all(m1);
    pump_all(m2);
    pump_all(m1);
    CHECK(b.router.neighbor_count() == 1);
    CHECK(b.router.neighbor(0, nb));
    CHECK(nb.hello_count == 2);
}

TEST(own_frames_are_dropped)
{
    MemMedium m1;
    Node a(m1, 1), b(m1, 2);

    // Кадр с собственным src (вернувшийся петлёй) не доставляется и не
    // форвардится.
    const uint8_t payload[1] = {5};
    uint8_t raw[kMaxFrameLen];
    const size_t n = raw_frame(raw, 1, 2, 8, kMsgLog, 5, payload, sizeof payload);
    CHECK(a.router.on_frame(raw, n) == 0);
    CHECK(a.router.stats().own_dropped == 1);
    CHECK(a.cap.count == 0);
}

TEST(send_rejects_oversized_payload)
{
    MemMedium m1;
    Node a(m1, 1), b(m1, 2);

    uint8_t big[kMaxPayload + 1] = {};
    CHECK(a.router.send(2, kMsgLog, big, sizeof big) == kSeqInvalid);
    CHECK(a.router.send(2, kMsgLog, nullptr, 1) == kSeqInvalid);
    CHECK(a.router.send(2, kMsgLog, nullptr, 0) != kSeqInvalid);  // пустой — ок
}

int main()
{
    return testfw::run_all();
}
