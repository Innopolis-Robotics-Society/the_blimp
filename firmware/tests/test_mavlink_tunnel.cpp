// Хост-тесты возвратного канала «PC-нода ↔ FC» (mavlink::MavlinkTunnel):
// исходящий MAVLink-поток FC -> hex в RPC_RESPONSE (команда "x"), входящий
// hex -> sink (тот же путь, что TELEMETRY-unwrap), кольцо с drop-oldest,
// фрагментация длинного ответа, "stat"/ошибки. Топология как в
// test_net_mavlink_bridge: FC(tunnel, id 1) <-> peer(id 2) на MemMedium.

#include "test_framework.hpp"

#include "core/mavlink/tunnel.hpp"
#include "core/net/net.hpp"

#include <cstring>
#include <string>
#include <vector>

using namespace blimp::net;
using blimp::mavlink::MavlinkTunnel;

namespace {

// Приёмник входящего MAVLink-потока туннеля (sink).
struct Sink {
    std::vector<uint8_t> bytes;

    static void fn(void *ctx, const uint8_t *data, size_t len)
    {
        Sink *self = static_cast<Sink *>(ctx);
        for (size_t i = 0; i < len; ++i) {
            self->bytes.push_back(data[i]);
        }
    }
};

// Журнал доставленных сообщений (как Capture в test_net_mavlink_bridge).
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

static void capture_fn(void *ctx, const Message &m)
{
    static_cast<Capture *>(ctx)->push(m);
}

NetConfig make_cfg(uint16_t id)
{
    NetConfig cfg;
    cfg.node_id = id;
    // Разные стартовые seq (как RNG в прошивке): ACK эхо-seq и собственные
    // кадры узла делят пространство seq — при одинаковых стартах ответ
    // коллайдится с ACK в дедуп-кеше соседа (проверено на железе — там
    // seq_start случайный, коллизия ~1/65536).
    cfg.seq_start = static_cast<uint16_t>(id * 4099);
    return cfg;
}

// Сторона FC: роутер + туннель; RPC_REQUEST — туннелю, прочее — в журнал
// (зеркало клея on_net_deliver в main.cpp).
struct Fc {
    MemPort port;
    Router router;
    MavlinkTunnel tunnel;
    Capture cap;

    Fc(MemMedium &m, uint16_t id)
        : port(m), router(make_cfg(id), port), tunnel(router)
    {
        port.bind(router);
        router.set_deliver(&Fc::deliver_fn, this);
    }

    static void deliver_fn(void *ctx, const Message &m)
    {
        Fc *self = static_cast<Fc *>(ctx);
        if (m.type == kMsgRpcRequest) {
            self->tunnel.on_rpc_request(m);
            return;
        }
        self->cap.push(m);
    }
};

// Сторона peer: роутер + журнал (все доставленные сообщения).
struct Peer {
    MemPort port;
    Router router;
    Capture cap;

    Peer(MemMedium &m, uint16_t id) : port(m), router(make_cfg(id), port)
    {
        port.bind(router);
        router.set_deliver(&capture_fn, &cap);
    }
};

// Прокачать эфир до высыхания (ответы/ACK могут рождаться при доставке).
void drain(MemMedium &m)
{
    for (int guard = 0; guard < 16; ++guard) {
        if (m.pump() == 0) {
            return;
        }
    }
}

// RPC-запрос peer -> FC (req_id, текст команды).
void ask(Peer &peer, uint16_t dst, uint8_t req_id, const char *cmd)
{
    uint8_t payload[kMaxPayload];
    const size_t n = make_rpc_request(payload, sizeof payload, req_id, cmd,
                                      std::strlen(cmd));
    CHECK(n > 0);
    (void)peer.router.send(dst, kMsgRpcRequest, payload, n, true);
}

// Hex (малые буквы) -> байты (эталонная разборка для сверки).
std::vector<uint8_t> hex_to_bytes(const uint8_t *hex, size_t len)
{
    std::vector<uint8_t> out;
    for (size_t i = 0; i + 1 < len; i += 2) {
        const auto d = [](uint8_t c) {
            return c <= '9' ? c - '0' : c - 'a' + 10;
        };
        out.push_back(static_cast<uint8_t>((d(hex[i]) << 4) | d(hex[i + 1])));
    }
    return out;
}

// Разобрать ЕДИНСТВЕННЫЙ RPC_RESPONSE из журнала (и проверить заголовок).
bool take_response(Capture &cap, uint8_t expect_req, uint8_t &status,
                   std::vector<uint8_t> &text)
{
    for (size_t i = 0; i < cap.count; ++i) {
        if (cap.items[i].type != kMsgRpcResponse) {
            continue;
        }
        uint8_t req_id = 0;
        const uint8_t *t = nullptr;
        size_t t_len = 0;
        if (!parse_rpc_response(cap.items[i].data, cap.items[i].len, req_id,
                                status, t, t_len)) {
            return false;
        }
        if (req_id != expect_req) {
            return false;
        }
        text.assign(t, t + t_len);
        return true;
    }
    return false;
}

}  // namespace

TEST(tunnel_pull_roundtrip)
{
    MemMedium medium;
    Fc fc(medium, 1);
    Peer peer(medium, 2);

    const uint8_t stream[] = {0xFD, 0x09, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00,
                              0x42};
    fc.tunnel.push(stream, sizeof stream);

    ask(peer, 1, 7, "x");
    drain(medium);

    uint8_t status = 0;
    std::vector<uint8_t> text;
    CHECK(take_response(peer.cap, 7, status, text));
    if (text.empty()) {
        return;
    }
    CHECK(status == 0);
    CHECK(text.size() == 2 * sizeof stream + 1);  // hex + '\n'
    CHECK(text.back() == '\n');
    const std::vector<uint8_t> got = hex_to_bytes(text.data(), text.size() - 1);
    CHECK(got.size() == sizeof stream);
    CHECK(std::memcmp(got.data(), stream, sizeof stream) == 0);
    CHECK(fc.tunnel.pending() == 0);
    // RPC_REQUEST потреблен туннелем — в журнал FC не попал.
    CHECK(fc.cap.count == 0);
}

TEST(tunnel_pull_splits_large)
{
    MemMedium medium;
    Fc fc(medium, 1);
    Peer peer(medium, 2);

    std::vector<uint8_t> stream;
    for (size_t i = 0; i < 1000; ++i) {
        stream.push_back(static_cast<uint8_t>(i % 251));
    }
    fc.tunnel.push(stream.data(), stream.size());

    // Выдача по kPullMaxBytes за ответ: 118*8 + 56.
    size_t got_total = 0;
    for (uint8_t req = 1; req <= 9; ++req) {
        ask(peer, 1, req, "x");
        drain(medium);
        uint8_t status = 0;
        std::vector<uint8_t> text;
        CHECK(take_response(peer.cap, req, status, text));
        if (text.empty()) {
            return;
        }
        CHECK(status == 0);
        CHECK(text.back() == '\n');
        const std::vector<uint8_t> got =
            hex_to_bytes(text.data(), text.size() - 1);
        CHECK(got.size() <= MavlinkTunnel::kPullMaxBytes);
        for (size_t i = 0; i < got.size(); ++i) {
            CHECK(got[i] == stream[got_total + i]);
        }
        got_total += got.size();
        // Журнал чистится под следующий запрос.
        peer.cap.count = 0;
    }
    CHECK(got_total == stream.size());
    CHECK(fc.tunnel.pending() == 0);
    CHECK(fc.tunnel.stats().tx_pull_bytes == stream.size());
}

TEST(tunnel_push_hex_to_sink)
{
    MemMedium medium;
    Fc fc(medium, 1);
    Peer peer(medium, 2);
    Sink sink;
    fc.tunnel.set_sink(&Sink::fn, &sink);

    ask(peer, 1, 3, "x fd0902");
    drain(medium);

    CHECK(sink.bytes.size() == 3);
    CHECK(sink.bytes[0] == 0xFD);
    CHECK(sink.bytes[1] == 0x09);
    CHECK(sink.bytes[2] == 0x02);
    CHECK(fc.tunnel.stats().rx_push_bytes == 3);

    uint8_t status = 0;
    std::vector<uint8_t> text;
    CHECK(take_response(peer.cap, 3, status, text));
    CHECK(status == 0);
    CHECK(text.size() == 1);  // пустой поток -> просто '\n'
}

TEST(tunnel_overflow_drops_oldest)
{
    MemMedium medium;
    Fc fc(medium, 1);
    Peer peer(medium, 2);

    std::vector<uint8_t> stream;
    for (size_t i = 0; i < 3000; ++i) {
        stream.push_back(static_cast<uint8_t>(i % 251));
    }
    fc.tunnel.push(stream.data(), stream.size());
    CHECK(fc.tunnel.stats().dropped == 3000 - MavlinkTunnel::kTxRingSize);
    CHECK(fc.tunnel.pending() == MavlinkTunnel::kTxRingSize);

    ask(peer, 1, 9, "x");
    drain(medium);
    uint8_t status = 0;
    std::vector<uint8_t> text;
    CHECK(take_response(peer.cap, 9, status, text));
    if (text.empty()) {
        return;
    }
    const std::vector<uint8_t> got = hex_to_bytes(text.data(), text.size() - 1);
    // Кольцо держит САМОЕ НОВОЕ: первый байт выдачи — stream[952].
    CHECK(got.size() == MavlinkTunnel::kPullMaxBytes);
    CHECK(got[0] == stream[3000 - MavlinkTunnel::kTxRingSize]);
}

TEST(tunnel_overflow_drops_aligned_to_push)
{
    MemMedium medium;
    Fc fc(medium, 1);
    Peer peer(medium, 2);

    // 10 кусков по 300 Б (каждый — «кадр»): дропы — только целыми кусками,
    // выдача начинается с границы куска (поток не рвётся посередине кадра).
    for (size_t k = 0; k < 10; ++k) {
        std::vector<uint8_t> chunk(300, static_cast<uint8_t>(k + 1));
        fc.tunnel.push(chunk.data(), chunk.size());
    }
    CHECK(fc.tunnel.pending() <= MavlinkTunnel::kTxRingSize);
    CHECK(fc.tunnel.stats().dropped % 300 == 0);

    ask(peer, 1, 1, "x");
    drain(medium);
    uint8_t status = 0;
    std::vector<uint8_t> text;
    CHECK(take_response(peer.cap, 1, status, text));
    if (text.empty()) {
        return;
    }
    const std::vector<uint8_t> got = hex_to_bytes(text.data(), text.size() - 1);
    CHECK(!got.empty());
    // Все байты выдачи — из ОДНОГО куска (границы соблюдены).
    const uint8_t marker = got[0];
    CHECK(marker >= 1);
    for (uint8_t b : got) {
        CHECK(b == marker);
    }
}

TEST(tunnel_response_lane_prioritized)
{
    MemMedium medium;
    Fc fc(medium, 1);
    Peer peer(medium, 2);

    // Поток телеметрии забивает кольцо, потом приходит «ответ» (кадр
    // PARAM_VALUE): срочная лента выдаёт его ПЕРЕД потоком.
    std::vector<uint8_t> bulk(300, 0x77);
    for (size_t k = 0; k < 10; ++k) {
        fc.tunnel.push(bulk.data(), bulk.size());
    }
    uint8_t urgent[20] = {};
    urgent[0] = 0xFD;                       // MAVLink v2
    urgent[1] = 14;                         // длина payload
    urgent[7] = 22;                         // msgid = PARAM_VALUE
    fc.tunnel.push(urgent, sizeof urgent);

    ask(peer, 1, 1, "x");
    drain(medium);
    uint8_t status = 0;
    std::vector<uint8_t> text;
    CHECK(take_response(peer.cap, 1, status, text));
    if (text.empty()) {
        return;
    }
    const std::vector<uint8_t> got = hex_to_bytes(text.data(), text.size() - 1);
    CHECK(got.size() >= sizeof urgent);
    CHECK(got[0] == 0xFD);      // первым идёт срочный кадр
    CHECK(got[7] == 22);
    CHECK(got[sizeof urgent] == 0x77);  // дальше — поток
}

TEST(tunnel_commands_and_errors)
{
    MemMedium medium;
    Fc fc(medium, 1);
    Peer peer(medium, 2);

    // Неизвестная команда -> status=1, "err unknown\n".
    ask(peer, 1, 1, "zzz");
    drain(medium);
    uint8_t status = 255;
    std::vector<uint8_t> text;
    CHECK(take_response(peer.cap, 1, status, text));
    if (text.empty()) {
        return;
    }
    CHECK(status == 1);
    CHECK(text.size() == 12);
    CHECK(std::memcmp(text.data(), "err unknown\n", 12) == 0);
    peer.cap.count = 0;

    // Плохой hex -> status=1, "err hex\n".
    ask(peer, 1, 2, "x zz");
    drain(medium);
    CHECK(take_response(peer.cap, 2, status, text));
    CHECK(status == 1);
    CHECK(std::memcmp(text.data(), "err hex\n", 8) == 0);
    peer.cap.count = 0;

    // "stat" -> счётчики (после 2 запросов и одного push выше — тут 3-й).
    fc.tunnel.push(reinterpret_cast<const uint8_t *>("ab"), 2);
    ask(peer, 1, 4, "stat");
    drain(medium);
    CHECK(take_response(peer.cap, 4, status, text));
    if (text.empty()) {
        return;
    }
    CHECK(status == 0);
    const std::string s(text.begin(), text.end() - 1);
    CHECK(s.rfind("req 3 ", 0) == 0);
    CHECK(s.find(" push 0 ") != std::string::npos);
    CHECK(s.find(" drop 0") != std::string::npos);
}

TEST(tunnel_response_is_single_frame)
{
    MemMedium medium;
    Fc fc(medium, 1);
    Peer peer(medium, 2);

    // Полное кольцо -> ответ максимального размера — ВСЁ РОВНО один кадр:
    // TX-кольцо uart2 (512 Б) не терпит всплесков фрагментов (см. tunnel.hpp).
    std::vector<uint8_t> stream(MavlinkTunnel::kTxRingSize, 0x5A);
    fc.tunnel.push(stream.data(), stream.size());

    ask(peer, 1, 5, "x");
    drain(medium);
    uint8_t status = 0;
    std::vector<uint8_t> text;
    CHECK(take_response(peer.cap, 5, status, text));
    if (text.empty()) {
        return;
    }
    CHECK(text.size() == 2 * MavlinkTunnel::kPullMaxBytes + 1);
    CHECK(text.back() == '\n');
    for (size_t i = 0; i < peer.cap.count; ++i) {
        if (peer.cap.items[i].type == kMsgRpcResponse) {
            CHECK(!peer.cap.items[i].was_fragmented);
            CHECK(peer.cap.items[i].len <= kMaxPayload);
        }
    }
}

int main()
{
    return testfw::run_all();
}
