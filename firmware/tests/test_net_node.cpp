// Тесты blimpnet: служебная логика узла (net_node.hpp) — HELLO-маяк по
// расписанию, PING -> PONG, прозрачность прочих типов (ECHO — прикладной).
// Топология: A(1) <-> B(2) на общем MemMedium.

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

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

// Узел с NodeApp: service-сообщения потребляются, остальные пишутся в capture.
struct Node {
    MemPort port;
    Router router;
    NodeApp app;
    Capture cap;

    static NetConfig make_cfg(uint16_t id, uint32_t neighbor_timeout_ms)
    {
        NetConfig cfg;
        cfg.node_id = id;
        cfg.neighbor_timeout_ms = neighbor_timeout_ms;
        return cfg;
    }

    Node(MemMedium &m, uint16_t id, uint8_t role, uint8_t ver,
         uint32_t neighbor_timeout_ms = 15000)
        : port(m), router(make_cfg(id, neighbor_timeout_ms), port),
          app(router, make_app_cfg(role, ver))
    {
        port.bind(router);
        router.set_deliver(&Node::deliver_fn, this);
    }

    static NodeApp::Config make_app_cfg(uint8_t role, uint8_t ver)
    {
        NodeApp::Config cfg;
        cfg.role = role;
        cfg.app_ver = ver;
        return cfg;
    }

    static void deliver_fn(void *ctx, const Message &m)
    {
        Node *self = static_cast<Node *>(ctx);
        if (!self->app.on_message(m)) {
            self->cap.push(m);
        }
    }
};

// Запись вызова колбэка CHANNEL_SWITCH.
struct SwitchCap {
    bool fired = false;
    uint8_t channel = 0;
    uint16_t delay = 0;

    static void fn(void *ctx, uint8_t ch, uint16_t delay_ms)
    {
        SwitchCap *self = static_cast<SwitchCap *>(ctx);
        self->fired = true;
        self->channel = ch;
        self->delay = delay_ms;
    }
};

}  // namespace

TEST(node_ping_pong)
{
    MemMedium ether;
    Node a(ether, 1, 0, 7);
    Node b(ether, 2, 1, 8);

    const uint8_t payload[] = {0xDE, 0xAD, 0xBE, 0xEF};
    a.router.send(2, kMsgPing, payload, sizeof payload);
    ether.pump();  // PING дошёл до B, B отправил PONG

    CHECK(b.cap.count == 0);  // PING потреблён NodeApp, приложению не доставлен

    ether.pump();  // PONG дошёл до A

    CHECK(a.cap.count == 1);
    CHECK(a.cap.items[0].type == kMsgPong);
    CHECK(a.cap.items[0].src == 2);
    CHECK(a.cap.items[0].len == sizeof payload);
    CHECK(std::memcmp(a.cap.items[0].data, payload, sizeof payload) == 0);
}

TEST(node_echo_delivered_to_app)
{
    MemMedium ether;
    Node a(ether, 1, 0, 7);
    Node b(ether, 2, 1, 8);

    // ECHO — прикладной тип: доставляется приложению (авто-ответа нет,
    // иначе эхо-ответ породил бы новый запрос — бесконечный обмен).
    const uint8_t payload[] = {1, 2, 3};
    a.router.send(2, kMsgEcho, payload, sizeof payload);
    ether.pump();

    CHECK(b.cap.count == 1);
    CHECK(b.cap.items[0].type == kMsgEcho);
    CHECK(b.cap.items[0].len == sizeof payload);
    CHECK(std::memcmp(b.cap.items[0].data, payload, sizeof payload) == 0);
}

TEST(node_other_types_pass_through)
{
    MemMedium ether;
    Node a(ether, 1, 0, 7);
    Node b(ether, 2, 1, 8);

    const uint8_t payload[] = {0x42};
    a.router.send(2, kMsgTelemetry, payload, sizeof payload);
    ether.pump();

    CHECK(b.cap.count == 1);  // не service — приложению
    CHECK(b.cap.items[0].type == kMsgTelemetry);
    CHECK(b.router.stats().delivered == 1);
}

TEST(node_hello_schedule_and_neighbors)
{
    MemMedium ether;
    Node a(ether, 1, 0, 7);
    Node b(ether, 2, 1, 8);

    // Первый tick — сразу.
    CHECK(b.app.tick(1000));
    ether.pump();

    Neighbor nb;
    CHECK(a.router.neighbor_count() == 1);
    CHECK(a.router.neighbor(0, nb));
    CHECK(nb.node_id == 2);
    CHECK(nb.role == 1);
    CHECK(nb.app_ver == 8);

    // Период не вышел — тишина.
    CHECK(!b.app.tick(1000 + 4999));
    ether.pump();
    CHECK(b.router.stats().tx_frames == 1);

    // Период вышел — снова HELLO.
    CHECK(b.app.tick(1000 + 5000));
    ether.pump();
    CHECK(b.router.stats().tx_frames == 2);
    CHECK(a.router.neighbor_count() == 1);
}

TEST(node_hello_wraparound)
{
    MemMedium ether;
    Node a(ether, 1, 0, 7);
    Node b(ether, 2, 1, 8);

    CHECK(b.app.tick(0xFFFFFFF0u));
    // После wraparound (0x00000044 - 0xFFFFFFF0 = 0x54 = 84 мс) — период
    // не вышел; а вот через 5000 мс — вышел.
    CHECK(!b.app.tick(0x00000044u));
    CHECK(b.app.tick(0x000013C8u));
}

TEST(node_neighbor_expiry)
{
    MemMedium ether;
    Node a(ether, 1, 0, 7, 1000);  // наблюдатель: таймаут соседа 1000 мс
    Node b(ether, 2, 1, 8);

    a.router.tick(1000);
    CHECK(b.app.tick(1000));  // HELLO от B
    ether.pump();
    CHECK(a.router.neighbor_count() == 1);

    // До таймаута сосед жив (условие отсечения строгое: > timeout).
    a.router.tick(2000);
    CHECK(a.router.neighbor_count() == 1);

    // Таймаут прошёл — сосед протух.
    a.router.tick(2002);
    CHECK(a.router.neighbor_count() == 0);

    // Свежий HELLO продлевает жизнь соседа (last_seen = now_ms_ = 2002).
    CHECK(b.app.tick(6000));  // период 5000 мс вышел
    ether.pump();
    CHECK(a.router.neighbor_count() == 1);
    a.router.tick(2500);      // 498 мс — ещё жив
    CHECK(a.router.neighbor_count() == 1);
    a.router.tick(3100);      // 1098 мс — протух снова
    CHECK(a.router.neighbor_count() == 0);
}

TEST(node_reboot_seq_avoids_dup_drop)
{
    MemMedium ether;
    Node a(ether, 1, 0, 7);

    // B «до ребута»: seq с 0 — A запоминает (2, 0), (2, 1) в дедуп-кеше.
    Node b1(ether, 2, 1, 8);
    a.router.tick(1000);
    b1.app.tick(1000);  // HELLO seq 0
    ether.pump();
    b1.app.tick(6000);  // HELLO seq 1 (период 5000)
    ether.pump();
    CHECK(a.router.neighbor_count() == 1);

    // «Ребут» B: тот же node id, seq стартует со 100 (эмуляция случайного
    // стартового seq) — новый HELLO не должен быть отброшен как дубликат.
    MemPort port2(ether);
    NetConfig cfg2;
    cfg2.node_id = 2;
    cfg2.seq_start = 100;
    Router r2(cfg2, port2);
    port2.bind(r2);
    r2.send_hello(1, 8);
    ether.pump();

    Neighbor nb;
    CHECK(a.router.neighbor_count() == 1);
    CHECK(a.router.neighbor(0, nb));
    CHECK(nb.hello_count == 3);  // все три HELLO доставлены, дубликата нет
}

TEST(node_channel_switch_payload_roundtrip)
{
    uint8_t buf[kChannelSwitchLen];
    CHECK(make_channel_switch(buf, sizeof buf, 6, 1500) == kChannelSwitchLen);
    CHECK(buf[0] == 6);
    CHECK(buf[1] == 0xDC);
    CHECK(buf[2] == 0x05);

    uint8_t channel = 0;
    uint16_t delay = 0;
    CHECK(parse_channel_switch(buf, sizeof buf, channel, delay));
    CHECK(channel == 6);
    CHECK(delay == 1500);

    // Битые входы отбрасываются.
    CHECK(make_channel_switch(buf, sizeof buf, 0, 0) == 0);
    CHECK(make_channel_switch(buf, sizeof buf, 14, 0) == 0);
    CHECK(!parse_channel_switch(buf, 2, channel, delay));
    CHECK(!parse_channel_switch(buf, 4, channel, delay));
    uint8_t bad[kChannelSwitchLen] = {0, 0, 0};
    CHECK(!parse_channel_switch(bad, sizeof bad, channel, delay));
}

TEST(node_channel_switch_consumed)
{
    MemMedium ether;
    Node a(ether, 1, 0, 7);
    Node b(ether, 2, 1, 8);

    SwitchCap cap;
    b.app.set_channel_switch(&SwitchCap::fn, &cap);

    uint8_t payload[kChannelSwitchLen];
    make_channel_switch(payload, sizeof payload, 11, 1500);
    a.router.send(kNodeBroadcast, kMsgChannelSwitch, payload, sizeof payload);
    ether.pump();

    // Дошёл, вызвал колбэк с параметрами, приложению НЕ доставлен.
    CHECK(cap.fired);
    CHECK(cap.channel == 11);
    CHECK(cap.delay == 1500);
    CHECK(b.cap.count == 0);

    // Узел без колбэка — сообщение потребляется молча, без ошибок.
    Node c(ether, 3, 1, 8);
    a.router.send(kNodeBroadcast, kMsgChannelSwitch, payload, sizeof payload);
    ether.pump();
    CHECK(b.cap.count == 0);
    CHECK(c.cap.count == 0);
}

TEST(node_rpc_payload_roundtrip)
{
    uint8_t buf[kMaxPayload];
    const char *cmd = "id 0x0013";
    CHECK(make_rpc_request(buf, sizeof buf, 42, cmd, 9) == 10);

    uint8_t req_id = 0;
    const uint8_t *text = nullptr;
    size_t text_len = 0;
    CHECK(parse_rpc_request(buf, 10, req_id, text, text_len));
    CHECK(req_id == 42);
    CHECK(text_len == 9);
    CHECK(std::memcmp(text, cmd, 9) == 0);

    CHECK(make_rpc_response(buf, sizeof buf, 42, 0,
                            reinterpret_cast<const uint8_t *>("ok\n"), 3) == 5);
    uint8_t status = 1;
    CHECK(parse_rpc_response(buf, 5, req_id, status, text, text_len));
    CHECK(req_id == 42);
    CHECK(status == 0);
    CHECK(text_len == 3);

    // Битые входы.
    CHECK(make_rpc_request(buf, sizeof buf, 1, nullptr, 0) == 0);
    CHECK(!parse_rpc_request(buf, 1, req_id, text, text_len));
    CHECK(!parse_rpc_response(buf, 1, req_id, status, text, text_len));
}

TEST(node_rpc_delivered_to_app)
{
    // RPC — прикладные сообщения: NodeApp их не потребляет, они идут
    // приложению (интеграционный слой выполняет команду и отвечает).
    MemMedium ether;
    Node a(ether, 1, 0, 7);
    Node b(ether, 2, 1, 8);

    uint8_t buf[kMaxPayload];
    const size_t n = make_rpc_request(buf, sizeof buf, 7, "info", 4);
    a.router.send(2, kMsgRpcRequest, buf, n);
    ether.pump();

    CHECK(b.cap.count == 1);
    CHECK(b.cap.items[0].type == kMsgRpcRequest);
    uint8_t req_id = 0;
    const uint8_t *text = nullptr;
    size_t text_len = 0;
    CHECK(parse_rpc_request(b.cap.items[0].data, b.cap.items[0].len,
                            req_id, text, text_len));
    CHECK(req_id == 7);

    // Ответ (длинный — фрагментацией) собирается на принимающей стороне.
    uint8_t out[300];
    for (size_t i = 0; i < sizeof out; ++i) {
        out[i] = static_cast<uint8_t>('a' + i % 26);
    }
    uint8_t resp[kMaxMessageLen];
    const size_t rn = make_rpc_response(resp, sizeof resp, 7, 0, out, sizeof out);
    CHECK(rn == 2 + sizeof out);
    CHECK(b.router.send_long(1, kMsgRpcResponse, resp, rn) != kSeqInvalid);
    while (ether.pump() > 0) {
    }

    CHECK(a.cap.count == 1);
    CHECK(a.cap.items[0].type == kMsgRpcResponse);
    CHECK(a.cap.items[0].was_fragmented);
    CHECK(a.cap.items[0].len == 2 + sizeof out);
    uint8_t status = 1;
    CHECK(parse_rpc_response(a.cap.items[0].data, a.cap.items[0].len,
                             req_id, status, text, text_len));
    CHECK(req_id == 7);
    CHECK(status == 0);
    CHECK(text_len == sizeof out);
    CHECK(std::memcmp(text, out, sizeof out) == 0);
}

int main()
{
    return testfw::run_all();
}
