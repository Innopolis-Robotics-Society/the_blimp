// Тесты адаптера «MAVLink внутри blimpnet» (net_mavlink_bridge.hpp):
// wrap/unwrap payload TELEMETRY (подтип-префикс), мост FC ↔ узел на MemMedium:
//   - наружу: кусок MAVLink-потока -> TELEMETRY-сообщение (как в прошивке
//     телеметрия FC уходит в esp1); длинные куски — фрагментацией;
//   - внутрь: TELEMETRY с подтипом MAVLink -> колбэк (в link);
//   - service (PING -> PONG) потребляется NodeApp, не доходя до колбэка;
//   - прочие сообщения/чужие подтипы считаются (наблюдаемость, RxNotice).
// Топология: FC(bridge, id 1) <-> peer(id 2) на общем MemMedium.

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

// Приёмник MAVLink-кусочков моста (колбэк sink).
struct Sink {
    static constexpr size_t kMax = 8;
    struct Item {
        size_t len = 0;
        uint8_t data[kMaxMessageLen] = {};
    };
    Item items[kMax];
    size_t count = 0;

    void push(const uint8_t *bytes, size_t len)
    {
        if (count >= kMax) {
            return;
        }
        Item &it = items[count++];
        it.len = len;
        for (size_t i = 0; i < len && i < kMaxMessageLen; ++i) {
            it.data[i] = bytes[i];
        }
    }

    static void fn(void *ctx, const uint8_t *bytes, size_t len)
    {
        static_cast<Sink *>(ctx)->push(bytes, len);
    }
};

// Журнал доставленных сообщений (как Capture в test_net_node).
struct Capture {
    static constexpr size_t kMax = 16;
    struct Item {
        uint16_t src = 0;
        uint8_t type = 0;
        bool was_fragmented = false;
        size_t len = 0;
        uint8_t data[kMaxMessageLen] = {};
    };
    Item items[kMax];
    size_t count = 0;

    void push(const Message &m)
    {
        if (count >= kMax) {
            return;
        }
        Item &it = items[count++];
        it.src = m.src;
        it.type = m.type;
        it.was_fragmented = m.was_fragmented;
        it.len = m.len;
        for (size_t i = 0; i < m.len && i < kMaxMessageLen; ++i) {
            it.data[i] = m.data[i];
        }
    }
};

// Соседний узел (peer): роутер + NodeApp, прикладное пишет в capture.
struct Node {
    MemPort port;
    Router router;
    NodeApp app;
    Capture cap;

    static NetConfig make_cfg(uint16_t id)
    {
        NetConfig cfg;
        cfg.node_id = id;
        return cfg;
    }

    static NodeApp::Config make_app_cfg()
    {
        NodeApp::Config cfg;
        cfg.role = 1;
        cfg.app_ver = 1;
        return cfg;
    }

    Node(MemMedium &m, uint16_t id)
        : port(m), router(make_cfg(id), port), app(router, make_app_cfg())
    {
        port.bind(router);
        router.set_deliver(&Node::deliver_fn, this);
    }

    static void deliver_fn(void *ctx, const Message &m)
    {
        Node *self = static_cast<Node *>(ctx);
        if (!self->app.on_message(m)) {
            self->cap.push(m);
        }
    }
};

// Узел FC: роутер + NodeApp + мост (обвязка как в интеграционном слое прошивки).
struct Fc {
    MemPort port;
    Router router;
    NodeApp app;
    MavlinkBridge bridge;
    Sink sink;

    Fc(MemMedium &m, uint16_t id)
        : port(m), router(Node::make_cfg(id), port), app(router, Node::make_app_cfg()),
          bridge(router, app)
    {
        port.bind(router);
        router.set_deliver(&MavlinkBridge::deliver_fn, &bridge);
        bridge.set_mavlink_sink(&Sink::fn, &sink);
    }
};

}  // namespace

TEST(mavlink_payload_wrap_unwrap)
{
    const uint8_t bytes[] = {0xFD, 0x0A, 0x01, 0x02};
    uint8_t payload[kMaxPayload];
    const size_t n =
        make_mavlink_payload(payload, sizeof payload, bytes, sizeof bytes);
    CHECK(n == 1 + sizeof bytes);
    CHECK(payload[0] == kTelemetryMavlink);

    const uint8_t *chunk = nullptr;
    size_t chunk_len = 0;
    CHECK(parse_mavlink_payload(payload, n, chunk, chunk_len));
    CHECK(chunk_len == sizeof bytes);
    CHECK(std::memcmp(chunk, bytes, sizeof bytes) == 0);
}

TEST(mavlink_payload_rejects_bad)
{
    const uint8_t bytes[] = {0x01};
    uint8_t payload[4] = {};
    CHECK(make_mavlink_payload(payload, 1, bytes, sizeof bytes) == 0);      // cap
    CHECK(make_mavlink_payload(payload, sizeof payload, nullptr, 1) == 0);  // нет данных
    CHECK(make_mavlink_payload(payload, sizeof payload, bytes, 0) == 0);    // пусто

    const uint8_t *chunk = nullptr;
    size_t chunk_len = 0;
    const uint8_t wrong_subtype[] = {0x02, 0xAA};
    const uint8_t too_short[] = {kTelemetryMavlink};
    CHECK(!parse_mavlink_payload(wrong_subtype, sizeof wrong_subtype, chunk,
                                 chunk_len));
    CHECK(!parse_mavlink_payload(too_short, sizeof too_short, chunk, chunk_len));
    CHECK(!parse_mavlink_payload(nullptr, 2, chunk, chunk_len));
}

TEST(bridge_tx_wraps_telemetry)
{
    MemMedium ether;
    Fc fc(ether, 1);
    Node peer(ether, 2);

    const uint8_t mav[] = {0xFD, 0x0A, 0x01, 0x02, 0x03};
    CHECK(fc.bridge.send_mavlink(mav, sizeof mav) != kSeqInvalid);
    ether.pump();

    CHECK(fc.bridge.stats().tx_msgs == 1);
    CHECK(fc.bridge.stats().tx_bytes == sizeof mav);
    CHECK(fc.bridge.stats().tx_failed == 0);
    CHECK(peer.cap.count == 1);
    CHECK(peer.cap.items[0].type == kMsgTelemetry);
    CHECK(peer.cap.items[0].src == 1);
    CHECK(peer.cap.items[0].len == 1 + sizeof mav);
    const uint8_t *chunk = nullptr;
    size_t chunk_len = 0;
    CHECK(parse_mavlink_payload(peer.cap.items[0].data,
                                peer.cap.items[0].len, chunk, chunk_len));
    CHECK(chunk_len == sizeof mav);
    CHECK(std::memcmp(chunk, mav, sizeof mav) == 0);
}

TEST(bridge_tx_long_fragmented)
{
    // Кусок длиннее 240 Б (напр. крупный кадр MAVLink) — фрагментацией,
    // на приёмной стороне собирается обратно (net_frag). 900 Б = 4 фрагмента —
    // максимум рабочей сборки (5-фрагментные сообщения >948 Б не собираются —
    // латентный баг net_frag, см. handoff-uart-fc-esp-2026-12-12).
    MemMedium ether;
    Fc fc(ether, 1);
    Node peer(ether, 2);

    uint8_t mav[900];
    for (size_t i = 0; i < sizeof mav; ++i) {
        mav[i] = static_cast<uint8_t>(i);
    }
    CHECK(fc.bridge.send_mavlink(mav, sizeof mav) != kSeqInvalid);
    for (int i = 0; i < 8 && peer.cap.count == 0; ++i) {
        ether.pump();
    }
    CHECK(fc.bridge.stats().tx_msgs == 1);
    CHECK(peer.cap.count == 1);
    CHECK(peer.cap.items[0].was_fragmented);
    CHECK(peer.cap.items[0].len == 1 + sizeof mav);
    const uint8_t *chunk = nullptr;
    size_t chunk_len = 0;
    CHECK(parse_mavlink_payload(peer.cap.items[0].data,
                                peer.cap.items[0].len, chunk, chunk_len));
    CHECK(chunk_len == sizeof mav);
    CHECK(std::memcmp(chunk, mav, sizeof mav) == 0);
}

TEST(bridge_tx_rejects_too_long)
{
    MemMedium ether;
    Fc fc(ether, 1);
    Node peer(ether, 2);

    uint8_t mav[kMaxMessageLen];
    std::memset(mav, 0x5A, sizeof mav);
    // Граница доставки: куски > kMaxMavlinkChunkLen не собираются на
    // приёмнике (латентный баг net_frag, «Ловушки» №5) — API их отвергает,
    // чтобы не было молчаливой потери «отправлено -> не доставлено».
    CHECK(fc.bridge.send_mavlink(mav, kMaxMavlinkChunkLen + 1) == kSeqInvalid);
    CHECK(fc.bridge.send_mavlink(mav, sizeof mav) == kSeqInvalid);
    CHECK(fc.bridge.send_mavlink(mav, 0) == kSeqInvalid);
    CHECK(fc.bridge.stats().tx_failed == 3);
    CHECK(fc.bridge.stats().tx_msgs == 0);

    CHECK(fc.bridge.send_mavlink(mav, kMaxMavlinkChunkLen) != kSeqInvalid);
    CHECK(fc.bridge.stats().tx_msgs == 1);
    for (int i = 0; i < 8 && peer.cap.count == 0; ++i) {
        ether.pump();
    }
    CHECK(peer.cap.count == 1);
    CHECK(peer.cap.items[0].len == 1 + kMaxMavlinkChunkLen);  // 4 фрагмента
    const uint8_t *chunk = nullptr;
    size_t chunk_len = 0;
    CHECK(parse_mavlink_payload(peer.cap.items[0].data,
                                peer.cap.items[0].len, chunk, chunk_len));
    CHECK(chunk_len == kMaxMavlinkChunkLen);
    CHECK(std::memcmp(chunk, mav, kMaxMavlinkChunkLen) == 0);
}

TEST(bridge_rx_to_sink)
{
    MemMedium ether;
    Fc fc(ether, 1);
    Node peer(ether, 2);

    const uint8_t mav[] = {0xFE, 0x05, 0x34};
    uint8_t payload[kMaxPayload];
    const size_t n =
        make_mavlink_payload(payload, sizeof payload, mav, sizeof mav);
    CHECK(n > 0);
    CHECK(peer.router.send(1, kMsgTelemetry, payload, n) != kSeqInvalid);
    ether.pump();

    CHECK(fc.bridge.stats().rx_msgs == 1);
    CHECK(fc.bridge.stats().rx_bytes == sizeof mav);
    CHECK(fc.sink.count == 1);
    CHECK(fc.sink.items[0].len == sizeof mav);
    CHECK(std::memcmp(fc.sink.items[0].data, mav, sizeof mav) == 0);

    const MavlinkBridge::RxNotice notice = fc.bridge.take_rx_notice();
    CHECK(notice.count == 1);
    CHECK(notice.last_src == 2);
    CHECK(notice.last_type == kMsgTelemetry);
    CHECK(fc.bridge.take_rx_notice().count == 0);  // уведомление сброшено
}

TEST(bridge_service_ping_consumed)
{
    MemMedium ether;
    Fc fc(ether, 1);
    Node peer(ether, 2);

    const uint8_t ts[4] = {1, 2, 3, 4};
    CHECK(peer.router.send(1, kMsgPing, ts, sizeof ts) != kSeqInvalid);
    ether.pump();  // PING дошёл до FC: NodeApp потребил, ушёл PONG

    CHECK(fc.sink.count == 0);  // service — до колбэка не доходит
    CHECK(fc.bridge.stats().rx_service == 1);
    CHECK(fc.bridge.stats().rx_other == 0);

    ether.pump();  // PONG дошёл до peer
    CHECK(peer.cap.count == 1);
    CHECK(peer.cap.items[0].type == kMsgPong);
    CHECK(peer.cap.items[0].src == 1);
    CHECK(peer.cap.items[0].len == sizeof ts);
    // PONG — эхо payload PING (таймстамп для RTT) — байт в байт.
    CHECK(std::memcmp(peer.cap.items[0].data, ts, sizeof ts) == 0);
}

TEST(bridge_rx_other_counted)
{
    MemMedium ether;
    Fc fc(ether, 1);
    Node peer(ether, 2);

    const uint8_t text[] = {'h', 'i'};
    CHECK(peer.router.send(1, kMsgEcho, text, sizeof text) != kSeqInvalid);
    ether.pump();

    CHECK(fc.sink.count == 0);
    CHECK(fc.bridge.stats().rx_other == 1);
    CHECK(fc.bridge.stats().rx_service == 0);

    // TELEMETRY с чужим подтипом — тоже «прочие» (не MAVLink).
    const uint8_t foreign[] = {0x02, 0xAA, 0xBB};
    CHECK(peer.router.send(1, kMsgTelemetry, foreign, sizeof foreign) !=
          kSeqInvalid);
    ether.pump();
    CHECK(fc.sink.count == 0);
    CHECK(fc.bridge.stats().rx_other == 2);

    const MavlinkBridge::RxNotice notice = fc.bridge.take_rx_notice();
    CHECK(notice.count == 2);
    CHECK(notice.last_type == kMsgTelemetry);
    CHECK(notice.last_src == 2);
}

int main()
{
    return testfw::run_all();
}
