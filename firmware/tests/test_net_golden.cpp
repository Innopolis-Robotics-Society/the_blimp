// Golden-векторы blimpnet: байты вычислены Python-зеркалом
// (tools/blimpnet/golden_vectors.py) и ДОЛЖНЫ совпадать с
// tools/blimpnet/tests/test_golden.py — одна и та же константа кадра
// проверяется в обоих стеках (стиль test_mavlink_dialect.cpp).
//
// Если C++ и Python разойдутся — один из двух тестов упадёт.

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

// VECTOR_HELLO: src=0x0001, dst=broadcast, ttl=8, type=HELLO, seq=1,
// payload=[role=2, app_ver=1].
const uint8_t kGoldenHello[] = {
    0xAA, 0x00, 0x01, 0x00, 0xFF, 0xFF, 0x08, 0x01, 0x01, 0x00, 0x02,
    0x02, 0x01, 0x1C, 0x95,
};

// VECTOR_COMMAND_ACKED: need_ack, src=0x1234, dst=0x0002, ttl=5, type=COMMAND,
// seq=0x0102, payload=DE AD BE EF.
const uint8_t kGoldenCommandAcked[] = {
    0xAA, 0x20, 0x34, 0x12, 0x02, 0x00, 0x05, 0x11, 0x02, 0x01, 0x04,
    0xDE, 0xAD, 0xBE, 0xEF, 0x57, 0xBA,
};

// VECTOR_MISSION_FRAGMENT: fragment, src=0x0007, dst=0x0003, ttl=4,
// type=MISSION, seq=0x0021, payload=[type=0x12][idx=2][total=3][AA 55]
// (последний фрагмент — короткий чанк допустим).
const uint8_t kGoldenMissionFragment[] = {
    0xAA, 0x10, 0x07, 0x00, 0x03, 0x00, 0x04, 0x12, 0x21, 0x00, 0x05,
    0x12, 0x02, 0x03, 0xAA, 0x55, 0x82, 0x05,
};

// VECTOR_ACK: src=0x0002, dst=0x1234, ttl=5, type=ACK, seq=0x0102 (эхо
// seq оригинала), payload пуст.
const uint8_t kGoldenAck[] = {
    0xAA, 0x00, 0x02, 0x00, 0x34, 0x12, 0x05, 0x04, 0x02, 0x01, 0x00,
    0xFD, 0x8E,
};

// VECTOR_V1_ROUTED: v1 (ver_flags=0x68: версия 1, need_ack, класс Command),
// src=0x0001, dst=0x0003, next_hop=0x0002, ttl=6, type=COMMAND, seq=0x0007,
// payload=01 02 03.
const uint8_t kGoldenV1Routed[] = {
    0xAA, 0x68, 0x01, 0x00, 0x03, 0x00, 0x02, 0x00, 0x06, 0x11, 0x07, 0x00,
    0x03, 0x01, 0x02, 0x03, 0xD2, 0x78,
};

// VECTOR_V1_TIMESYNC_RESP: v1 (ver_flags=0x48), src=0x0000, dst=0x0001,
// next_hop=0x0001, ttl=8, type=TIME_SYNC_RESP, seq=0x0005; payload =
// t1=0x1000, t2=0x2000, t3=0x2001 (u32 LE).
const uint8_t kGoldenV1TimesyncResp[] = {
    0xAA, 0x48, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x08, 0x09, 0x05, 0x00,
    0x0C, 0x00, 0x10, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x01, 0x20, 0x00,
    0x00, 0xEF, 0x95,
};

// VECTOR_V1_RPC_REQUEST: v1 (ver_flags=0x48), src=0x0002, dst=0x0001,
// next_hop=0x0001, ttl=4, type=RPC_REQUEST, seq=0x0009; payload =
// [req_id=7][counter=1 LE][tag 8 Б]["info"], tag = HMAC-SHA256(key[i]=i,
// 07 01 00 00 00 || "info")[:8] — кросс-проверка net_crypto.hpp.
const uint8_t kGoldenV1RpcRequest[] = {
    0xAA, 0x48, 0x02, 0x00, 0x01, 0x00, 0x01, 0x00, 0x04, 0x06, 0x09, 0x00,
    0x11, 0x07, 0x01, 0x00, 0x00, 0x00, 0x32, 0x6A, 0x04, 0x7E, 0xD7, 0x0E,
    0x1A, 0x04, 0x69, 0x6E, 0x66, 0x6F, 0x13, 0x4A,
};

const uint8_t kGoldenV1RpcAuthTag[8] = {
    0x32, 0x6A, 0x04, 0x7E, 0xD7, 0x0E, 0x1A, 0x04,
};

size_t encode_checked(const Frame &f, const uint8_t *golden, size_t golden_len)
{
    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);
    CHECK(n == golden_len);
    CHECK(n == 0 || std::memcmp(buf, golden, golden_len) == 0);
    return n;
}

}  // namespace

TEST(golden_hello_encode)
{
    Frame f;
    f.src = 0x0001;
    f.dst = kNodeBroadcast;
    f.ttl = 8;
    f.type = kMsgHello;
    f.seq = 0x0001;
    f.len = 2;
    f.payload[0] = 0x02;  // role
    f.payload[1] = 0x01;  // app_ver
    encode_checked(f, kGoldenHello, sizeof kGoldenHello);
}

TEST(golden_command_acked_encode)
{
    Frame f;
    f.ver_flags = kFlagNeedAck;
    f.src = 0x1234;
    f.dst = 0x0002;
    f.ttl = 5;
    f.type = kMsgCommand;
    f.seq = 0x0102;
    f.len = 4;
    f.payload[0] = 0xDE;
    f.payload[1] = 0xAD;
    f.payload[2] = 0xBE;
    f.payload[3] = 0xEF;
    encode_checked(f, kGoldenCommandAcked, sizeof kGoldenCommandAcked);
}

TEST(golden_mission_fragment_encode)
{
    Frame f;
    f.ver_flags = kFlagFragment;
    f.src = 0x0007;
    f.dst = 0x0003;
    f.ttl = 4;
    f.type = kMsgMission;
    f.seq = 0x0021;
    f.len = 5;
    f.payload[0] = 0x12;  // type (эхо)
    f.payload[1] = 0x02;  // idx (последний)
    f.payload[2] = 0x03;  // total
    f.payload[3] = 0xAA;
    f.payload[4] = 0x55;
    encode_checked(f, kGoldenMissionFragment, sizeof kGoldenMissionFragment);
}

TEST(golden_ack_encode)
{
    Frame f;
    f.src = 0x0002;
    f.dst = 0x1234;
    f.ttl = 5;
    f.type = kMsgAck;
    f.seq = 0x0102;
    f.len = 0;
    encode_checked(f, kGoldenAck, sizeof kGoldenAck);
}

TEST(golden_vectors_decode)
{
    Frame f;

    CHECK(decode_frame(kGoldenHello, sizeof kGoldenHello, &f));
    CHECK(f.src == 0x0001);
    CHECK(f.dst == kNodeBroadcast);
    CHECK(f.ttl == 8);
    CHECK(f.type == kMsgHello);
    CHECK(f.seq == 0x0001);
    CHECK(f.len == 2);
    CHECK(f.payload[0] == 0x02 && f.payload[1] == 0x01);

    CHECK(decode_frame(kGoldenCommandAcked, sizeof kGoldenCommandAcked, &f));
    CHECK(f.need_ack());
    CHECK(!f.is_fragment());
    CHECK(f.src == 0x1234);
    CHECK(f.dst == 0x0002);
    CHECK(f.type == kMsgCommand);
    CHECK(f.seq == 0x0102);
    CHECK(f.len == 4);
    CHECK(f.payload[0] == 0xDE && f.payload[3] == 0xEF);

    CHECK(decode_frame(kGoldenMissionFragment, sizeof kGoldenMissionFragment, &f));
    CHECK(f.is_fragment());
    CHECK(!f.need_ack());
    CHECK(f.src == 0x0007);
    CHECK(f.dst == 0x0003);
    CHECK(f.type == kMsgMission);
    CHECK(f.seq == 0x0021);
    CHECK(f.len == 5);
    FragHeader fh;
    CHECK(parse_frag_payload(f, &fh));
    CHECK(fh.type == kMsgMission);
    CHECK(fh.idx == 2);
    CHECK(fh.total == 3);
    CHECK(fh.chunk_len == 2);
    CHECK(fh.chunk != nullptr && fh.chunk[0] == 0xAA && fh.chunk[1] == 0x55);

    CHECK(decode_frame(kGoldenAck, sizeof kGoldenAck, &f));
    CHECK(f.type == kMsgAck);
    CHECK(f.src == 0x0002);
    CHECK(f.dst == 0x1234);
    CHECK(f.seq == 0x0102);
    CHECK(f.len == 0);
}

TEST(golden_vectors_through_stream_parser)
{
    // Те же байты, но вперемешку с мусором и порванные на куски — потоковый
    // путь (UART) обязан собрать ровно эти кадры.
    uint8_t stream[3 * kMaxFrameLen];
    size_t n = 0;
    stream[n++] = 0x00;  // мусор перед первым кадром
    stream[n++] = 0x7E;
    std::memcpy(stream + n, kGoldenHello, sizeof kGoldenHello);
    n += sizeof kGoldenHello;
    std::memcpy(stream + n, kGoldenAck, sizeof kGoldenAck);
    n += sizeof kGoldenAck;
    stream[n++] = 0xAA;  // оборванный sync в конце

    Parser p;
    for (size_t i = 0; i < n; ++i) {
        p.feed(stream[i]);
    }

    Frame f;
    CHECK(p.pop(&f));
    CHECK(f.type == kMsgHello);
    CHECK(p.pop(&f));
    CHECK(f.type == kMsgAck);
    CHECK(!p.pop(&f));
    CHECK(p.stats().junk_bytes == 2);
}

TEST(golden_v1_routed)
{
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
    encode_checked(f, kGoldenV1Routed, sizeof kGoldenV1Routed);

    Frame g;
    CHECK(decode_frame(kGoldenV1Routed, sizeof kGoldenV1Routed, &g));
    CHECK(g.version() == kProtoVersion1);
    CHECK(g.next_hop == 0x0002);
    CHECK(g.need_ack());
    CHECK(g.traffic_class() == kCommand);
    CHECK(g.payload[0] == 0x01 && g.payload[2] == 0x03);
}

TEST(golden_v1_timesync_resp)
{
    Frame f;
    f.set_version(kProtoVersion1);
    f.set_traffic_class(kCommand);
    f.src = 0x0000;
    f.dst = 0x0001;
    f.next_hop = 0x0001;
    f.ttl = 8;
    f.type = kMsgTimeSyncResp;
    f.seq = 0x0005;
    f.len = static_cast<uint8_t>(
        make_time_sync_response(f.payload, kMaxPayload, 0x00001000, 0x00002000,
                                0x00002001));
    encode_checked(f, kGoldenV1TimesyncResp, sizeof kGoldenV1TimesyncResp);

    Frame g;
    CHECK(decode_frame(kGoldenV1TimesyncResp, sizeof kGoldenV1TimesyncResp, &g));
    CHECK(g.type == kMsgTimeSyncResp);
    uint32_t t1 = 0;
    uint32_t t2 = 0;
    uint32_t t3 = 0;
    CHECK(parse_time_sync_response(g.payload, g.len, t1, t2, t3));
    CHECK(t1 == 0x00001000 && t2 == 0x00002000 && t3 == 0x00002001);
}

TEST(golden_v1_rpc_request)
{
    // Тег HMAC-SHA256 обязан совпадать с tools/blimpnet/auth.py.
    uint8_t key[kRpcAuthKeyLen];
    for (size_t i = 0; i < sizeof key; ++i) {
        key[i] = static_cast<uint8_t>(i);
    }
    uint8_t tag[kRpcAuthTagLen];
    rpc_auth_tag(key, 7, 1, reinterpret_cast<const uint8_t *>("info"), 4, tag);
    CHECK(std::memcmp(tag, kGoldenV1RpcAuthTag, sizeof tag) == 0);

    Frame f;
    f.set_version(kProtoVersion1);
    f.set_traffic_class(kCommand);
    f.src = 0x0002;
    f.dst = 0x0001;
    f.next_hop = 0x0001;
    f.ttl = 4;
    f.type = kMsgRpcRequest;
    f.seq = 0x0009;
    f.len = static_cast<uint8_t>(
        make_rpc_request_v1(f.payload, kMaxPayload, key, 7, 1, "info", 4));
    CHECK(f.len == kRpcReqV1HeaderLen + 4);
    encode_checked(f, kGoldenV1RpcRequest, sizeof kGoldenV1RpcRequest);

    Frame g;
    CHECK(decode_frame(kGoldenV1RpcRequest, sizeof kGoldenV1RpcRequest, &g));
    RpcRequestV1 req;
    CHECK(verify_rpc_request_v1(key, g.payload, g.len, &req) ==
          RpcAuthStatus::kOk);
    CHECK(req.req_id == 7 && req.counter == 1 && req.cmd_len == 4);
}

TEST(golden_v1_stream_mixed_with_v0)
{
    // v0 и v1 в одном потоке: оба разбираются (совместимость по версии).
    uint8_t stream[3 * kMaxFrameLen];
    size_t n = 0;
    std::memcpy(stream + n, kGoldenV1Routed, sizeof kGoldenV1Routed);
    n += sizeof kGoldenV1Routed;
    std::memcpy(stream + n, kGoldenAck, sizeof kGoldenAck);
    n += sizeof kGoldenAck;
    std::memcpy(stream + n, kGoldenV1RpcRequest, sizeof kGoldenV1RpcRequest);
    n += sizeof kGoldenV1RpcRequest;

    Parser p;
    p.feed(stream, n);
    Frame f;
    CHECK(p.pop(&f));
    CHECK(f.version() == kProtoVersion1);
    CHECK(p.pop(&f));
    CHECK(f.version() == kProtoVersion0);
    CHECK(p.pop(&f));
    CHECK(f.version() == kProtoVersion1);
    CHECK(!p.pop(&f));
    CHECK(p.stats().version_errors == 0);
}

int main()
{
    return testfw::run_all();
}
