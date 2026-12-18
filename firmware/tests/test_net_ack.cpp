// Тесты blimpnet: надёжность need_ack — ACK, повторы (3 x 500 мс),
// исчерпание попыток, пере-ACK на дубликатах. Топология: A(1) <-> B(2).

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

struct Capture {
    static constexpr size_t kMax = 8;
    struct Item {
        uint16_t src = 0;
        uint16_t seq = 0;
        uint8_t type = 0;
        size_t len = 0;
        uint8_t data[kMaxPayload] = {};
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
        it.seq = m.seq;
        it.type = m.type;
        it.len = m.len;
        for (size_t i = 0; i < m.len && i < kMaxPayload; ++i) {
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

}  // namespace

TEST(ack_closes_pending_on_success)
{
    MemMedium m;
    Node a(m, 1), b(m, 2);

    const uint8_t payload[3] = {1, 2, 3};
    const uint16_t seq = a.router.send(2, kMsgCommand, payload, sizeof payload, true);
    CHECK(seq != kSeqInvalid);
    CHECK(a.router.pending_count() == 1);

    pump_all(m);

    CHECK(b.cap.count == 1);
    CHECK(b.router.stats().ack_sent == 1);
    CHECK(a.router.pending_count() == 0);
    CHECK(a.router.stats().acked == 1);
    CHECK(a.router.stats().retransmits == 0);
}

TEST(retry_after_lost_frame)
{
    MemMedium m;
    Node a(m, 1), b(m, 2);

    const uint8_t payload[2] = {0xDE, 0xAD};
    m.drop_next(1);  // первая передача потеряна

    const uint16_t seq = a.router.send(2, kMsgCommand, payload, sizeof payload, true);
    CHECK(seq != kSeqInvalid);
    pump_all(m);
    CHECK(b.cap.count == 0);
    CHECK(a.router.pending_count() == 1);

    // До таймаута — тишина.
    a.router.tick(499);
    pump_all(m);
    CHECK(b.cap.count == 0);
    CHECK(a.router.stats().retransmits == 0);

    // Таймаут 500 мс — повтор; на этот раз доходит.
    a.router.tick(500);
    pump_all(m);
    CHECK(b.cap.count == 1);
    CHECK(b.cap.items[0].seq == seq);
    CHECK(a.router.stats().retransmits == 1);
    CHECK(a.router.pending_count() == 0);
    CHECK(a.router.stats().acked == 1);
}

TEST(lost_ack_triggers_dup_reack)
{
    MemMedium m;
    Node a(m, 1), b(m, 2);

    const uint8_t payload[1] = {0x42};
    const uint16_t seq = a.router.send(2, kMsgCommand, payload, sizeof payload, true);
    CHECK(seq != kSeqInvalid);

    // Данные доходят, ACK теряется.
    m.drop_next(1);  // ближайший enqueue (ACK от B) — потерян
    pump_all(m);
    CHECK(b.cap.count == 1);
    CHECK(a.router.pending_count() == 1);  // ACK не пришёл

    // Повтор данных: B видит дубликат (src,seq), но пере-ACK'ает — иначе
    // ретрансмиссия никогда не закроется. Приложению дубликат не доставляется.
    a.router.tick(500);
    pump_all(m);
    CHECK(b.cap.count == 1);
    CHECK(b.router.stats().ack_sent == 2);
    CHECK(a.router.pending_count() == 0);
    CHECK(a.router.stats().acked == 1);
    CHECK(a.router.stats().retransmits == 1);
}

TEST(exhaustion_after_max_attempts)
{
    MemMedium m;
    Node a(m, 1), b(m, 2);

    const uint8_t payload[1] = {0x01};
    m.drop_next(3);  // все передачи теряются (3 x 500 мс)

    const uint16_t seq = a.router.send(2, kMsgCommand, payload, sizeof payload, true);
    CHECK(seq != kSeqInvalid);
    CHECK(a.router.pending_count() == 1);

    pump_all(m);
    a.router.tick(500);   // повтор 2
    pump_all(m);
    CHECK(a.router.pending_count() == 1);
    a.router.tick(1000);  // повтор 3
    pump_all(m);
    CHECK(a.router.pending_count() == 1);
    a.router.tick(1500);  // попытки исчерпаны
    pump_all(m);

    CHECK(a.router.pending_count() == 0);
    CHECK(a.router.stats().retransmits == 2);  // 3 передачи всего
    CHECK(a.router.stats().send_failed == 1);
    CHECK(a.router.stats().acked == 0);
    CHECK(b.cap.count == 0);
}

TEST(no_retry_without_need_ack)
{
    MemMedium m;
    Node a(m, 1), b(m, 2);

    const uint8_t payload[1] = {0x01};
    m.drop_next(1);
    CHECK(a.router.send(2, kMsgTelemetry, payload, sizeof payload) != kSeqInvalid);
    CHECK(a.router.pending_count() == 0);

    a.router.tick(5000);
    pump_all(m);
    CHECK(a.router.stats().retransmits == 0);
    CHECK(b.cap.count == 0);
}

TEST(ack_from_other_node_does_not_close_pending)
{
    MemMedium m;
    Node a(m, 1), b(m, 2);

    const uint8_t payload[1] = {0x01};
    const uint16_t seq = a.router.send(2, kMsgCommand, payload, sizeof payload, true);
    CHECK(seq != kSeqInvalid);

    // ACK с нужным seq, но от чужого узла (src != 2) — pending не закрывается.
    Frame ack;
    ack.src = 9;
    ack.dst = 1;
    ack.ttl = 8;
    ack.type = kMsgAck;
    ack.seq = seq;
    uint8_t raw[kMaxFrameLen];
    const size_t n = encode_frame(ack, raw, sizeof raw);
    CHECK(a.router.on_frame(raw, n) == 0);
    CHECK(a.router.pending_count() == 1);

    // Настоящий ACK от B закрывает.
    pump_all(m);
    CHECK(a.router.pending_count() == 0);
}

TEST(pending_slots_are_limited)
{
    MemMedium m;
    Node a(m, 1), b(m, 2);

    const uint8_t payload[1] = {0x01};
    for (size_t i = 0; i < Router::kMaxPending; ++i) {
        CHECK(a.router.send(2, kMsgCommand, payload, sizeof payload, true) != kSeqInvalid);
    }
    // Очередь ACK переполнена — отказ (без динамики места нет).
    CHECK(a.router.send(2, kMsgCommand, payload, sizeof payload, true) == kSeqInvalid);
    CHECK(a.router.stats().send_failed == 1);
    CHECK(a.router.pending_count() == Router::kMaxPending);
}

TEST(broadcast_ignores_need_ack)
{
    MemMedium m;
    Node a(m, 1), b(m, 2);

    // need_ack на broadcast игнорируется: ACK'али бы все получатели.
    const uint8_t payload[1] = {0x01};
    CHECK(a.router.send(kNodeBroadcast, kMsgCommand, payload, sizeof payload, true) !=
          kSeqInvalid);
    CHECK(a.router.pending_count() == 0);

    pump_all(m);
    CHECK(b.cap.count == 1);
    CHECK(b.router.stats().ack_sent == 0);

    a.router.tick(5000);
    CHECK(a.router.stats().retransmits == 0);
}

int main()
{
    return testfw::run_all();
}
