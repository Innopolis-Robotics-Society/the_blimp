// Тесты blimpnet: фрагментация (payload > 240) и сборка на приёме.
// Формат фрагмента: [type][idx][total][chunk...], type кадра = исходный тип,
// флаг fragment=1. См. docs/p2p-network.md и tools/blimpnet (зеркало).

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

// Транспорт-перехватчик: складывает все исходящие кадры (для разбора
// фрагментов без сети).
struct CaptureTx : Transport {
    static constexpr size_t kMax = 16;
    uint8_t frames[kMax][kMaxFrameLen] = {};
    size_t lens[kMax] = {};
    size_t count = 0;

    bool transmit(const uint8_t *frame, size_t len) override
    {
        if (count >= kMax || len > kMaxFrameLen) {
            return false;
        }
        for (size_t i = 0; i < len; ++i) {
            frames[count][i] = frame[i];
        }
        lens[count] = len;
        ++count;
        return true;
    }
};

struct Capture {
    static constexpr size_t kMax = 4;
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

NetConfig make_cfg(uint16_t id)
{
    NetConfig cfg;
    cfg.node_id = id;
    return cfg;
}

// Паттерн-полезная нагрузка длины len.
void fill_pattern(uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        buf[i] = static_cast<uint8_t>((i * 7 + 3) & 0xFF);
    }
}

}  // namespace

TEST(frag_count_math)
{
    CHECK(frag_count(1) == 1);
    CHECK(frag_count(kFragChunkSize) == 1);
    CHECK(frag_count(kFragChunkSize + 1) == 2);
    CHECK(frag_count(2 * kFragChunkSize) == 2);
    CHECK(frag_count(2 * kFragChunkSize + 1) == 3);
    CHECK(frag_count(kMaxMessageLen) == kMaxFragments);
}

TEST(send_long_splits_into_fragments)
{
    CaptureTx tx;
    NetConfig cfg = make_cfg(1);
    Router a(cfg, tx);

    uint8_t payload[600];
    fill_pattern(payload, sizeof payload);
    const uint16_t last_seq = a.send_long(2, kMsgMission, payload, sizeof payload);
    CHECK(last_seq != kSeqInvalid);
    CHECK(tx.count == 3);
    CHECK(a.stats().frag_sent == 3);

    // Разбираем фрагменты: заголовки [type][idx][total] и чанки.
    size_t offset = 0;
    for (size_t i = 0; i < 3; ++i) {
        Frame f;
        CHECK(decode_frame(tx.frames[i], tx.lens[i], &f));
        CHECK(f.is_fragment());
        CHECK(f.type == kMsgMission);
        CHECK(f.dst == 2);
        CHECK(f.len == kFragHeaderLen + (i < 2 ? kFragChunkSize : 600 - 2 * kFragChunkSize));
        CHECK(f.payload[0] == kMsgMission);  // эхо типа в заголовке фрагмента
        CHECK(f.payload[1] == i);
        CHECK(f.payload[2] == 3);
        const size_t chunk = f.len - kFragHeaderLen;
        CHECK(std::memcmp(&f.payload[kFragHeaderLen], payload + offset, chunk) == 0);
        offset += chunk;
    }
    CHECK(offset == sizeof payload);
}

TEST(send_long_under_max_payload_is_plain_send)
{
    CaptureTx tx;
    NetConfig cfg = make_cfg(1);
    Router a(cfg, tx);

    const uint8_t payload[4] = {1, 2, 3, 4};
    CHECK(a.send_long(2, kMsgCommand, payload, sizeof payload) != kSeqInvalid);
    CHECK(tx.count == 1);

    Frame f;
    CHECK(decode_frame(tx.frames[0], tx.lens[0], &f));
    CHECK(!f.is_fragment());
    CHECK(f.len == 4);
}

TEST(reassembles_out_of_order_fragments)
{
    CaptureTx tx_a;
    Router a(make_cfg(5), tx_a);

    uint8_t payload[600];
    fill_pattern(payload, sizeof payload);
    CHECK(a.send_long(6, kMsgFileChunk, payload, sizeof payload) != kSeqInvalid);
    CHECK(tx_a.count == 3);

    // Приёмник: фрагменты в обратном порядке (2, 1, 0).
    CaptureTx tx_b;
    Router b(make_cfg(6), tx_b);
    Capture cap;
    b.set_deliver(&Capture::fn, &cap);

    CHECK(b.on_frame(tx_a.frames[2], tx_a.lens[2]) == 0);
    CHECK(b.on_frame(tx_a.frames[1], tx_a.lens[1]) == 0);
    CHECK(b.on_frame(tx_a.frames[0], tx_a.lens[0]) == 1);

    CHECK(cap.count == 1);
    CHECK(cap.items[0].was_fragmented);
    CHECK(cap.items[0].src == 5);
    CHECK(cap.items[0].type == kMsgFileChunk);
    CHECK(cap.items[0].len == sizeof payload);
    CHECK(std::memcmp(cap.items[0].data, payload, sizeof payload) == 0);
    CHECK(b.stats().frag_reassembled == 1);
}

TEST(reassembles_interleaved_senders)
{
    // Два источника шлют фрагменты одного типа одновременно: ключ сборки
    // (src, type) не путает их.
    CaptureTx tx_a, tx_d;
    Router a(make_cfg(5), tx_a);
    Router d(make_cfg(6), tx_d);

    uint8_t payload_a[500], payload_d[300];
    fill_pattern(payload_a, sizeof payload_a);
    for (size_t i = 0; i < sizeof payload_d; ++i) {
        payload_d[i] = static_cast<uint8_t>(255 - (i & 0xFF));
    }
    CHECK(a.send_long(7, kMsgMission, payload_a, sizeof payload_a) != kSeqInvalid);
    CHECK(d.send_long(7, kMsgMission, payload_d, sizeof payload_d) != kSeqInvalid);
    CHECK(tx_a.count == 3);
    CHECK(tx_d.count == 2);

    CaptureTx tx_b;
    Router b(make_cfg(7), tx_b);
    Capture cap;
    b.set_deliver(&Capture::fn, &cap);

    CHECK(b.on_frame(tx_a.frames[0], tx_a.lens[0]) == 0);
    CHECK(b.on_frame(tx_d.frames[0], tx_d.lens[0]) == 0);
    CHECK(b.on_frame(tx_a.frames[1], tx_a.lens[1]) == 0);
    CHECK(b.on_frame(tx_d.frames[1], tx_d.lens[1]) == 1);  // D собран (2 фр.)
    CHECK(b.on_frame(tx_a.frames[2], tx_a.lens[2]) == 1);  // A собран (3 фр.)

    CHECK(cap.count == 2);
    // Порядок доставки: сначала D (собрался первым), потом A.
    CHECK(cap.items[0].src == 6);
    CHECK(cap.items[0].len == sizeof payload_d);
    CHECK(std::memcmp(cap.items[0].data, payload_d, sizeof payload_d) == 0);
    CHECK(cap.items[1].src == 5);
    CHECK(cap.items[1].len == sizeof payload_a);
    CHECK(std::memcmp(cap.items[1].data, payload_a, sizeof payload_a) == 0);
}

TEST(malformed_fragments_are_dropped)
{
    CaptureTx tx_a;
    Router a(make_cfg(5), tx_a);

    uint8_t payload[600];
    fill_pattern(payload, sizeof payload);
    CHECK(a.send_long(6, kMsgMission, payload, sizeof payload) != kSeqInvalid);

    // Ломаем заголовок фрагмента: idx >= total.
    uint8_t raw[kMaxFrameLen];
    std::memcpy(raw, tx_a.frames[0], tx_a.lens[0]);
    Frame f;
    CHECK(decode_frame(raw, tx_a.lens[0], &f));
    f.payload[1] = 9;  // idx = 9
    uint8_t fixed[kMaxFrameLen];
    const size_t n = encode_frame(f, fixed, sizeof fixed);

    CaptureTx tx_b;
    Router b(make_cfg(6), tx_b);
    CHECK(b.on_frame(fixed, n) == 0);
    CHECK(b.stats().frag_dropped == 1);

    // Флаг fragment без валидного заголовка — тоже отсекается.
    Frame g;
    g.src = 5;
    g.dst = 6;
    g.ttl = 8;
    g.type = kMsgMission;
    g.seq = 77;
    g.len = 2;
    g.set_fragment(true);
    const size_t n2 = encode_frame(g, fixed, sizeof fixed);
    CHECK(b.on_frame(fixed, n2) == 0);
    CHECK(b.stats().frag_dropped == 2);
}

TEST(send_long_limits)
{
    CaptureTx tx;
    Router a(make_cfg(5), tx);

    uint8_t payload[kMaxMessageLen + 1];
    fill_pattern(payload, sizeof payload);
    CHECK(a.send_long(6, kMsgMission, payload, sizeof payload) == kSeqInvalid);

    uint8_t ok[kMaxMessageLen];
    fill_pattern(ok, sizeof ok);
    CHECK(a.send_long(6, kMsgMission, ok, sizeof ok) != kSeqInvalid);
    CHECK(tx.count == kMaxFragments);
}

TEST(duplicate_fragment_not_reassembled_twice)
{
    CaptureTx tx_a;
    Router a(make_cfg(5), tx_a);

    uint8_t payload[600];
    fill_pattern(payload, sizeof payload);
    CHECK(a.send_long(6, kMsgMission, payload, sizeof payload) != kSeqInvalid);

    CaptureTx tx_b;
    Router b(make_cfg(6), tx_b);
    Capture cap;
    b.set_deliver(&Capture::fn, &cap);

    CHECK(b.on_frame(tx_a.frames[0], tx_a.lens[0]) == 0);
    CHECK(b.on_frame(tx_a.frames[1], tx_a.lens[1]) == 0);
    // Полная копия второго фрагмента (другой seq — как ретрансмиссия с новым
    // seq её нельзя, а вот зеркальный дубль кадра с тем же seq отсечётся
    // дедупом раньше; здесь проверяем саму сборку).
    CHECK(b.on_frame(tx_a.frames[2], tx_a.lens[2]) == 1);
    CHECK(cap.count == 1);

    // Дубликаты уже собранных фрагментов ничего не ломают.
    CHECK(b.on_frame(tx_a.frames[0], tx_a.lens[0]) == 0);
    CHECK(b.on_frame(tx_a.frames[2], tx_a.lens[2]) == 0);
    CHECK(cap.count == 1);
}

int main()
{
    return testfw::run_all();
}
