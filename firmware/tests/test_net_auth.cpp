// Тесты blimpnet v1: аутентификация RPC — HMAC-SHA256 (RFC 4231/FIPS 180-4),
// тег запроса, anti-replay (монотонный счётчик). Приём корректных запросов,
// отклонение подделанных и переигранных. Спецификация: docs/p2p-network.md
// (раздел «аутентификация RPC»).

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

void hex_to_bytes(const char *hex, uint8_t *out, size_t out_len)
{
    for (size_t i = 0; i < out_len; ++i) {
        unsigned v = 0;
        std::sscanf(hex + i * 2, "%2x", &v);
        out[i] = static_cast<uint8_t>(v);
    }
}

bool digest_is(const uint8_t digest[Sha256::kDigestLen], const char *hex)
{
    uint8_t want[Sha256::kDigestLen];
    hex_to_bytes(hex, want, sizeof want);
    return std::memcmp(digest, want, sizeof want) == 0;
}

void fill_key(uint8_t key[kRpcAuthKeyLen])
{
    for (size_t i = 0; i < kRpcAuthKeyLen; ++i) {
        key[i] = static_cast<uint8_t>(i);
    }
}

}  // namespace

TEST(sha256_known_vectors)
{
    uint8_t d[Sha256::kDigestLen];

    sha256(nullptr, 0, d);
    CHECK(digest_is(d, "e3b0c44298fc1c149afbf4c8996fb924"
                       "27ae41e4649b934ca495991b7852b855"));

    const uint8_t abc[] = {'a', 'b', 'c'};
    sha256(abc, sizeof abc, d);
    CHECK(digest_is(d, "ba7816bf8f01cfea414140de5dae2223"
                       "b00361a396177a9cb410ff61f20015ad"));

    const char *two_blocks = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    sha256(reinterpret_cast<const uint8_t *>(two_blocks),
           std::strlen(two_blocks), d);
    CHECK(digest_is(d, "248d6a61d20638b8e5c026930c3e6039"
                       "a33ce45964ff2167f6ecedd419db06c1"));
}

TEST(hmac_sha256_rfc4231_vectors)
{
    uint8_t d[Sha256::kDigestLen];

    // RFC 4231, case 1: key = 20 x 0x0b, data = "Hi There".
    uint8_t key1[20];
    for (size_t i = 0; i < sizeof key1; ++i) {
        key1[i] = 0x0b;
    }
    const char *msg1 = "Hi There";
    hmac_sha256(key1, sizeof key1, reinterpret_cast<const uint8_t *>(msg1),
                std::strlen(msg1), d);
    CHECK(digest_is(d, "b0344c61d8db38535ca8afceaf0bf12b8"
                       "81dc200c9833da726e9376c2e32cff7"));

    // RFC 4231, case 2: key = "Jefe", data = "what do ya want for nothing?".
    const char *key2 = "Jefe";
    const char *msg2 = "what do ya want for nothing?";
    hmac_sha256(reinterpret_cast<const uint8_t *>(key2), std::strlen(key2),
                reinterpret_cast<const uint8_t *>(msg2), std::strlen(msg2), d);
    CHECK(digest_is(d, "5bdcc146bf60754e6a042426089575c7"
                       "5a003f089d2739839dec58b964ec3843"));
}

TEST(rpc_request_v1_roundtrip)
{
    uint8_t key[kRpcAuthKeyLen];
    fill_key(key);

    uint8_t payload[kMaxPayload];
    const char *cmd = "reboot";
    const size_t n = make_rpc_request_v1(payload, sizeof payload, key, 7, 1,
                                         cmd, std::strlen(cmd));
    CHECK(n == kRpcReqV1HeaderLen + std::strlen(cmd));
    CHECK(payload[0] == 7);  // req_id

    RpcRequestV1 req;
    CHECK(verify_rpc_request_v1(key, payload, n, &req) == RpcAuthStatus::kOk);
    CHECK(req.req_id == 7);
    CHECK(req.counter == 1);
    CHECK(req.cmd_len == std::strlen(cmd));
    CHECK(std::memcmp(req.cmd, cmd, req.cmd_len) == 0);

    // Обратная связь с макетом v0-схемы: make_rpc_request_v1 отклоняет мусор.
    CHECK(make_rpc_request_v1(payload, 5, key, 7, 1, cmd, std::strlen(cmd)) == 0);
    CHECK(make_rpc_request_v1(payload, sizeof payload, key, 7, 1, nullptr, 0) == 0);
}

TEST(rpc_auth_rejects_tampered)
{
    uint8_t key[kRpcAuthKeyLen];
    fill_key(key);

    uint8_t payload[kMaxPayload];
    const char *cmd = "save config";
    const size_t n = make_rpc_request_v1(payload, sizeof payload, key, 3, 10,
                                         cmd, std::strlen(cmd));

    // Подмена команды («reboot» вместо «save») — тег не сходится.
    uint8_t bad[kMaxPayload];
    std::memcpy(bad, payload, n);
    bad[kRpcReqV1HeaderLen] = 'r';
    CHECK(verify_rpc_request_v1(key, bad, n) == RpcAuthStatus::kBadTag);

    // Побитовая порча тега.
    std::memcpy(bad, payload, n);
    bad[5] ^= 0x01;
    CHECK(verify_rpc_request_v1(key, bad, n) == RpcAuthStatus::kBadTag);

    // Порча счётчика (перехват и правка) — тег не сходится.
    std::memcpy(bad, payload, n);
    bad[1] ^= 0x01;
    CHECK(verify_rpc_request_v1(key, bad, n) == RpcAuthStatus::kBadTag);

    // Чужой ключ.
    uint8_t other[kRpcAuthKeyLen];
    fill_key(other);
    other[0] ^= 0xFF;
    CHECK(verify_rpc_request_v1(other, payload, n) == RpcAuthStatus::kBadTag);

    // Обрезанный/пустой payload.
    CHECK(verify_rpc_request_v1(key, payload, kRpcReqV1HeaderLen) ==
          RpcAuthStatus::kBadFormat);
    CHECK(verify_rpc_request_v1(key, nullptr, n) == RpcAuthStatus::kBadFormat);
}

TEST(rpc_auth_rejects_replay)
{
    uint8_t key[kRpcAuthKeyLen];
    fill_key(key);
    RpcAuthGate gate;
    gate.set_key(key);

    uint8_t payload[kMaxPayload];
    size_t n = make_rpc_request_v1(payload, sizeof payload, key, 1, 5, "arm", 3);
    RpcRequestV1 req;
    CHECK(gate.check(2, payload, n, &req) == RpcAuthStatus::kOk);
    CHECK(req.counter == 5);

    // Тот же запрос повторно (переигрывание) — отклонён.
    CHECK(gate.check(2, payload, n) == RpcAuthStatus::kReplay);
    // Старый счётчик (повтор более раннего запроса) — отклонён.
    n = make_rpc_request_v1(payload, sizeof payload, key, 2, 4, "arm", 3);
    CHECK(gate.check(2, payload, n) == RpcAuthStatus::kReplay);
    // Свежий счётчик — принят.
    n = make_rpc_request_v1(payload, sizeof payload, key, 3, 6, "arm", 3);
    CHECK(gate.check(2, payload, n) == RpcAuthStatus::kOk);

    // Счётчик ведётся на каждого отправителя: узел 9 начинает со своего.
    n = make_rpc_request_v1(payload, sizeof payload, key, 1, 2, "info", 4);
    CHECK(gate.check(9, payload, n) == RpcAuthStatus::kOk);

    // Подделка между проверками статуса не протекает в kOk.
    n = make_rpc_request_v1(payload, sizeof payload, key, 4, 7, "reboot", 6);
    payload[kRpcReqV1HeaderLen + 1] ^= 0x20;
    CHECK(gate.check(2, payload, n) == RpcAuthStatus::kBadTag);
}

int main()
{
    return testfw::run_all();
}
