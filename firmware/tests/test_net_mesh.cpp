// Тесты blimpnet: in-memory сеть из 3 узлов A(1) — B(2) — C(3).
// Ключевой сценарий: A→C через B (multi-hop), включая потери и ретрансмиссии,
// фрагментацию и broadcast. B — чистый реле (dst != B).

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

struct Capture {
    static constexpr size_t kMax = 8;
    struct Item {
        uint16_t src = 0;
        uint8_t type = 0;
        uint16_t seq = 0;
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
        it.type = m.type;
        it.seq = m.seq;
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

// Топология: m1 = {A, B}, m2 = {B, C}. У B два интерфейса (fanout).
struct Mesh {
    MemMedium m1;
    MemMedium m2;
    Node a;
    Node b;
    Node c;
    MemPort b2;

    Mesh() : a(m1, 1), b(m1, 2), c(m2, 3), b2(m2)
    {
        b2.bind(b.router);
        b.fan.add(&b2);
    }

    // Прокачивает оба эфира до затишья (максимум — защита от петель).
    void pump_all()
    {
        for (int i = 0; i < 64; ++i) {
            if (m1.pump() + m2.pump() == 0) {
                return;
            }
        }
    }

    // Один «такт» каждого эфира.
    void step()
    {
        m1.pump();
        m2.pump();
    }
};

void fill_pattern(uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        buf[i] = static_cast<uint8_t>((i * 11 + 5) & 0xFF);
    }
}

}  // namespace

TEST(multihop_unicast_with_ack)
{
    Mesh net;

    const uint8_t payload[4] = {0xC0, 0xFF, 0xEE, 0x01};
    const uint16_t seq = net.a.router.send(3, kMsgCommand, payload, sizeof payload, true);
    CHECK(seq != kSeqInvalid);
    net.pump_all();

    // C получил сообщение через B; ACK прошёл обратно тем же путём.
    CHECK(net.c.cap.count == 1);
    CHECK(net.c.cap.items[0].src == 1);
    CHECK(net.c.cap.items[0].type == kMsgCommand);
    CHECK(net.c.cap.items[0].len == 4);
    CHECK(net.a.router.pending_count() == 0);
    CHECK(net.a.router.stats().acked == 1);

    // B реле: ничего себе не доставил, форвардил данные и ACK.
    CHECK(net.b.cap.count == 0);
    CHECK(net.b.router.stats().forwarded == 2);
    CHECK(net.c.router.stats().ack_sent == 1);

    // A не получил ничего лишнего (эхо своего кадра отсечено).
    CHECK(net.a.cap.count == 0);
}

TEST(multihop_retry_recovers_lost_second_hop)
{
    Mesh net;

    const uint8_t payload[3] = {1, 2, 3};
    net.m2.drop_next(1);  // первая копия на участке B->C потеряна

    const uint16_t seq = net.a.router.send(3, kMsgCommand, payload, sizeof payload, true);
    CHECK(seq != kSeqInvalid);
    net.pump_all();

    // Пока тишина: до C ничего не дошло, ACK нет.
    CHECK(net.c.cap.count == 0);
    CHECK(net.a.router.pending_count() == 1);

    // Ретрансмиссия A: B пропустит дубликат (need_ack!) дальше — иначе
    // повтор не пройдёт через дедуп-реле; C доставит и пере-ACK'нет.
    net.a.router.tick(500);
    net.pump_all();

    CHECK(net.c.cap.count == 1);
    CHECK(net.c.cap.items[0].seq == seq);
    CHECK(net.a.router.pending_count() == 0);
    CHECK(net.a.router.stats().acked == 1);
    CHECK(net.a.router.stats().retransmits == 1);
    CHECK(net.b.router.stats().dup_dropped == 1);
}

TEST(multihop_fragmented_message)
{
    Mesh net;

    uint8_t payload[700];
    fill_pattern(payload, sizeof payload);
    CHECK(net.a.router.send_long(3, kMsgMission, payload, sizeof payload, true) != kSeqInvalid);
    net.pump_all();

    CHECK(net.c.cap.count == 1);
    CHECK(net.c.cap.items[0].was_fragmented);
    CHECK(net.c.cap.items[0].type == kMsgMission);
    CHECK(net.c.cap.items[0].len == sizeof payload);
    CHECK(std::memcmp(net.c.cap.items[0].data, payload, sizeof payload) == 0);

    // Каждый фрагмент подтверждён; B форвардил фрагменты и ACK'и.
    CHECK(net.a.router.pending_count() == 0);
    CHECK(net.a.router.stats().acked == 3);
    CHECK(net.c.router.stats().frag_reassembled == 1);
}

TEST(multihop_fragment_retry_with_loss)
{
    Mesh net;

    uint8_t payload[500];
    fill_pattern(payload, sizeof payload);
    net.m2.drop_next(1);  // один из фрагментов на B->C потерян

    CHECK(net.a.router.send_long(3, kMsgFileChunk, payload, sizeof payload, true) != kSeqInvalid);
    net.pump_all();
    CHECK(net.c.cap.count == 0);  // не собралось

    net.a.router.tick(500);  // ретрансмиссии (в т.ч. потерянного фрагмента)
    net.pump_all();

    CHECK(net.c.cap.count == 1);
    CHECK(net.c.cap.items[0].was_fragmented);
    CHECK(net.c.cap.items[0].len == sizeof payload);
    CHECK(std::memcmp(net.c.cap.items[0].data, payload, sizeof payload) == 0);
    CHECK(net.a.router.pending_count() == 0);
}

TEST(multihop_broadcast_reaches_all)
{
    Mesh net;

    const uint8_t payload[2] = {0x55, 0xAA};
    CHECK(net.a.router.send(kNodeBroadcast, kMsgTelemetry, payload, sizeof payload) !=
          kSeqInvalid);
    net.pump_all();

    CHECK(net.a.cap.count == 0);
    CHECK(net.b.cap.count == 1);
    CHECK(net.c.cap.count == 1);
    CHECK(net.c.cap.items[0].src == 1);
    CHECK(net.c.cap.items[0].type == kMsgTelemetry);

    // Копии, вернувшиеся петлёй, отсечены дедупом (петли нет).
    CHECK(net.b.router.stats().dup_dropped >= 1);
}

TEST(multihop_status_and_debug)
{
    Mesh net;

    net.a.router.send_hello(1, 1);
    net.pump_all();

    // C видит A через B (hops == 1) — таблица соседей для отладки.
    CHECK(net.c.router.neighbor_count() == 1);
    Neighbor nb;
    CHECK(net.c.router.neighbor(0, nb));
    CHECK(nb.node_id == 1);
    CHECK(nb.hops == 1);

    // PING/PONG через реле — работают как обычные сообщения.
    const uint8_t ping[2] = {0x00, 0x01};
    CHECK(net.a.router.send(3, kMsgPing, ping, sizeof ping, true) != kSeqInvalid);
    net.pump_all();
    CHECK(net.c.cap.count == 1);
    CHECK(net.c.cap.items[0].type == kMsgPing);
    CHECK(net.a.router.pending_count() == 0);
}

int main()
{
    return testfw::run_all();
}
