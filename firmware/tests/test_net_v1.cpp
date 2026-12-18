// Тесты blimpnet v1: версионирование кадров (v0/v1), v1-раскладка (next_hop),
// классы QoS в ver/flags, совместимость v0/v1 в одном потоке, next-hop
// форвардинг и flood-fallback в роутере. Спецификация: docs/p2p-network.md
// (раздел «Переход с v0 на v1»). Топология: A(1) — B(2) — C(3) (как
// test_net_mesh: m1 = {A, B}, m2 = {B, C}, у B два интерфейса).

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
        uint8_t type = 0;
        uint8_t version = 0;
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
        it.type = m.type;
        it.version = m.version;
        it.len = m.len;
        for (size_t i = 0; i < m.len && i < kMaxMessageLen; ++i) {
            it.data[i] = m.data[i];
        }
    }
};

// Транспорт-шпион: пишет копии уходящих кадров и прокидывает их дальше.
struct SpyTransport : Transport {
    static constexpr size_t kMax = 16;
    uint8_t frames[kMax][kMaxFrameLen];
    size_t lens[kMax];
    size_t count = 0;
    Transport *inner = nullptr;

    bool transmit(const uint8_t *frame, size_t len) override
    {
        if (count < kMax && len <= kMaxFrameLen) {
            std::memcpy(frames[count], frame, len);
            lens[count] = len;
            ++count;
        }
        return inner == nullptr || inner->transmit(frame, len);
    }
};

struct Node {
    MemPort port;
    MemFanout fan;
    SpyTransport spy;
    Router router;
    Capture cap;

    static NetConfig make_cfg(uint16_t id, uint8_t version)
    {
        NetConfig cfg;
        cfg.node_id = id;
        cfg.proto_version = version;
        return cfg;
    }

    Node(MemMedium &m, uint16_t id, uint8_t version)
        : port(m), router(make_cfg(id, version), spy)
    {
        spy.inner = &fan;
        fan.add(&port);
        port.bind(router);
        router.set_deliver(&Capture::fn, &cap);
    }
};

// Топология: m1 = {A, B}, m2 = {B, C}; у B два интерфейса (fanout).
struct Mesh {
    MemMedium m1;
    MemMedium m2;
    Node a;
    Node b;
    Node c;
    MemPort b2;

    explicit Mesh(uint8_t version)
        : a(m1, 1, version), b(m1, 2, version), c(m2, 3, version), b2(m2)
    {
        b2.bind(b.router);
        b.fan.add(&b2);
    }

    void pump_all()
    {
        for (int i = 0; i < 64; ++i) {
            if (m1.pump() + m2.pump() == 0) {
                return;
            }
        }
    }
};

}  // namespace

TEST(v1_frame_roundtrip)
{
    // v1-кадр: next_hop на проводе, класс QoS в битах [3..2].
    Frame f;
    f.set_version(kProtoVersion1);
    f.set_need_ack(true);
    f.set_traffic_class(kCommand);
    f.src = 0x0001;
    f.dst = 0x0003;
    f.next_hop = 0x0002;
    f.ttl = 6;
    f.type = kMsgCommand;
    f.seq = 0x0007;
    f.len = 3;
    f.payload[0] = 0x01;
    f.payload[1] = 0x02;
    f.payload[2] = 0x03;

    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);
    CHECK(n == kHeaderLenV1 + 3 + kCrcLen);
    CHECK(buf[kOffNextHopV1] == 0x02);
    CHECK(buf[kOffNextHopV1 + 1] == 0x00);
    CHECK(buf[kOffTtlV1] == 6);
    CHECK(buf[kOffTypeV1] == kMsgCommand);

    Frame g;
    CHECK(decode_frame(buf, n, &g));
    CHECK(g.version() == kProtoVersion1);
    CHECK(g.src == 0x0001);
    CHECK(g.dst == 0x0003);
    CHECK(g.next_hop == 0x0002);
    CHECK(g.ttl == 6);
    CHECK(g.type == kMsgCommand);
    CHECK(g.seq == 0x0007);
    CHECK(g.need_ack());
    CHECK(g.traffic_class() == kCommand);
    CHECK(g.len == 3);
    CHECK(g.payload[2] == 0x03);
}

TEST(v1_class_bits_wire)
{
    Frame f;
    f.set_version(kProtoVersion1);
    f.set_traffic_class(kCritical);
    f.type = kMsgAck;
    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);
    CHECK(n > 0);
    CHECK((buf[kOffVerFlags] & kClassMask) >> kFlagClassShift ==
          static_cast<uint8_t>(kCritical));
    // У v0-кадра класс выводится из типа (биты свободны).
    Frame v0;
    v0.type = kMsgAck;
    CHECK(v0.traffic_class() == kCritical);
    v0.type = kMsgFileChunk;
    CHECK(v0.traffic_class() == kBulk);
    v0.type = kMsgTelemetry;
    CHECK(v0.traffic_class() == kTelemetry);
}

TEST(v1_max_payload_frame)
{
    Frame f;
    f.set_version(kProtoVersion1);
    f.src = 1;
    f.dst = 2;
    f.ttl = 4;
    f.type = kMsgLog;
    f.seq = 9;
    f.len = kMaxPayload;
    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);
    CHECK(n == kMaxFrameLen);  // 13 + 240 + 2 = 255
    Frame g;
    CHECK(decode_frame(buf, n, &g));
    CHECK(g.len == kMaxPayload);
}

TEST(v1_encode_rejects_reserved_version)
{
    Frame f;
    f.set_version(2);
    f.len = 1;
    f.payload[0] = 1;
    uint8_t buf[kMaxFrameLen];
    CHECK(encode_frame(f, buf, sizeof buf) == 0);

    // Отказ send() (версия 2..3) учитывается в stats().send_failed —
    // наравне с остальными отказами send().
    MemMedium m;
    Node a(m, 1, kProtoVersion1);
    Node b(m, 2, kProtoVersion1);
    CHECK(a.router.send(2, kMsgTelemetry, nullptr, 0, false, 2) ==
          kSeqInvalid);
    CHECK(a.router.stats().send_failed == 1);
}

TEST(v0_v1_share_one_stream)
{
    // v0- и v1-кадры вперемешку в одном UART-потоке разбираются оба.
    Frame v0;
    v0.src = 1;
    v0.dst = 2;
    v0.ttl = 3;
    v0.type = kMsgTelemetry;
    v0.seq = 10;
    v0.len = 2;
    v0.payload[0] = 0xDE;
    v0.payload[1] = 0xAD;

    Frame v1;
    v1.set_version(kProtoVersion1);
    v1.src = 2;
    v1.dst = 1;
    v1.next_hop = 1;
    v1.ttl = 3;
    v1.type = kMsgCommand;
    v1.seq = 11;
    v1.len = 1;
    v1.payload[0] = 0xBE;

    uint8_t stream[2 * kMaxFrameLen];
    size_t total = encode_frame(v0, stream, sizeof stream);
    total += encode_frame(v1, stream + total, sizeof stream - total);
    CHECK(total > 0);

    Parser p;
    p.feed(stream, total);
    Frame g;
    CHECK(p.pop(&g));
    CHECK(g.version() == kProtoVersion0);
    CHECK(g.seq == 10);
    CHECK(p.pop(&g));
    CHECK(g.version() == kProtoVersion1);
    CHECK(g.seq == 11);
    CHECK(g.next_hop == 1);
    CHECK(!p.pop(&g));
    CHECK(p.stats().version_errors == 0);
}

TEST(router_v1_send_sets_next_hop)
{
    // Два круга HELLO: B рекламирует маршрут к C — A шлёт next_hop = B.
    Mesh net(kProtoVersion1);

    net.a.router.send_hello(0, 0);
    net.b.router.send_hello(0, 0);
    net.c.router.send_hello(0, 0);
    net.pump_all();
    net.a.router.send_hello(0, 0);
    net.b.router.send_hello(0, 0);
    net.c.router.send_hello(0, 0);
    net.pump_all();

    uint16_t nh = 0;
    uint8_t cost = 0;
    CHECK(net.a.router.routes().next_hop(3, nh, cost));
    CHECK(nh == 2);   // next-hop — B
    CHECK(cost == 2);  // A -> B -> C

    net.a.spy.count = 0;
    CHECK(net.a.router.send(3, kMsgTelemetry, nullptr, 0) != kSeqInvalid);
    CHECK(net.a.spy.count == 1);
    Frame f;
    CHECK(decode_frame(net.a.spy.frames[0], net.a.spy.lens[0], &f));
    CHECK(f.version() == kProtoVersion1);
    CHECK(f.next_hop == 2);  // выбран next-hop B
    net.pump_all();
    CHECK(net.c.cap.count == 1);
    CHECK(net.c.cap.items[0].type == kMsgTelemetry);
    CHECK(net.c.cap.items[0].version == kProtoVersion1);
}

TEST(router_v1_flood_fallback_without_route)
{
    // Без маршрута v1-кадр идёт с flood-маркером 0xFFFF (семантика v0).
    Mesh net(kProtoVersion1);

    net.a.router.send(3, kMsgTelemetry, nullptr, 0);
    Frame f;
    CHECK(decode_frame(net.a.spy.frames[0], net.a.spy.lens[0], &f));
    CHECK(f.next_hop == kNodeBroadcast);  // flood-fallback
    net.pump_all();
    CHECK(net.c.cap.count == 1);  // дошло через B по flood
}

TEST(router_v1_relay_only_when_addressed)
{
    // Кадр с чужим next_hop реле не форвардит (nh_dropped).
    Mesh net(kProtoVersion1);

    Frame f;
    f.set_version(kProtoVersion1);
    f.src = 1;
    f.dst = 3;
    f.next_hop = 3;  // адресован C напрямую — B не реле
    f.ttl = 8;
    f.type = kMsgTelemetry;
    f.seq = 1;
    uint8_t buf[kMaxFrameLen];
    size_t n = encode_frame(f, buf, sizeof buf);
    net.b.router.on_frame(buf, n);
    CHECK(net.b.router.stats().nh_dropped == 1);
    CHECK(net.b.router.stats().forwarded == 0);

    // Тот же кадр с next_hop = B: B форвардит.
    f.next_hop = 2;
    f.seq = 2;
    n = encode_frame(f, buf, sizeof buf);
    net.b.router.on_frame(buf, n);
    CHECK(net.b.router.stats().forwarded == 1);
}

TEST(ack_echoes_request_version)
{
    // Узел v1 отвечает ACK в версии запроса: v0-запрос -> v0-ACK.
    Mesh net(kProtoVersion1);

    Frame f;
    f.src = 9;
    f.dst = 2;
    f.ttl = 8;
    f.type = kMsgCommand;
    f.seq = 77;
    f.set_need_ack(true);
    uint8_t buf[kMaxFrameLen];
    size_t n = encode_frame(f, buf, sizeof buf);
    net.b.spy.count = 0;
    net.b.router.on_frame(buf, n);
    CHECK(net.b.router.stats().ack_sent == 1);
    CHECK(net.b.spy.count == 1);
    Frame ack;
    CHECK(decode_frame(net.b.spy.frames[0], net.b.spy.lens[0], &ack));
    CHECK(ack.version() == kProtoVersion0);  // эхо версии запроса
    CHECK(ack.type == kMsgAck);
    CHECK(ack.seq == 77);

    // v1-запрос -> v1-ACK (маршрут к 9 неизвестен — flood-маркер).
    f.set_version(kProtoVersion1);
    f.next_hop = 2;
    f.seq = 78;
    n = encode_frame(f, buf, sizeof buf);
    net.b.router.on_frame(buf, n);
    CHECK(decode_frame(net.b.spy.frames[net.b.spy.count - 1],
                       net.b.spy.lens[net.b.spy.count - 1], &ack));
    CHECK(ack.version() == kProtoVersion1);
    CHECK(ack.next_hop == kNodeBroadcast);
}

int main()
{
    return testfw::run_all();
}
