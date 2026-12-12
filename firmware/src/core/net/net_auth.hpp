#pragma once

// blimpnet: аутентификация RPC-команд (v1). Спецификация:
// docs/p2p-network.md (раздел «аутентификация RPC»).
//
// Модель: общий предустановленный ключ (PSK, 32 Б) сети + монотонный счётчик
// запросов на отправителя (защита от переигрывания).
//
// Payload RPC_REQUEST (0x06) в кадре v1:
//   [0]     req_id u8
//   [1..4]  counter u32 LE   (строго возрастает на отправителя)
//   [5..12] tag 8 Б          (HMAC-SHA256(key, req_id || counter || cmd)[0..8])
//   [13..]  cmd (текст команды)
// Payload RPC_REQUEST в кадре v0 — как раньше: [req_id][cmd] (без проверок).
// Схема payload выбирается по версии КАДРА: аутентифицирующий приёмник
// обязан принимать только кадры v1 (v0-запрос — «незащищённый», политика
// приёмника: отклонять при включённой аутентификации).
//
// Проверки (RpcAuthGate::check): формат, подлинность тега, свежесть счётчика
// (counter > последнего принятого от src — иначе kReplay). Ответы (0x7)
// в v1 не подписываются (ограничение v1, см. спеку).
//
// Чистое ядро: без HAL/динамики. Тег проверяется HMAC-SHA256 (net_crypto.hpp)
// до чтения команды — подделанный payload не выполняется.

#include "core/net/net_crypto.hpp"
#include "core/net/net_types.hpp"

namespace blimp::net {

constexpr size_t kRpcAuthKeyLen = 32;                       // PSK (HMAC-SHA256)
constexpr size_t kRpcAuthTagLen = 8;                        // усечённый тег
constexpr size_t kRpcReqV1HeaderLen = 1 + 4 + kRpcAuthTagLen;  // 13

// Статус проверки аутентификации RPC-запроса.
enum class RpcAuthStatus : uint8_t {
    kOk = 0,
    kBadFormat = 1,   // payload не по схеме v1
    kBadTag = 2,      // тег не сошёлся (подделка / чужой ключ)
    kReplay = 3,      // counter не свежий (переигрывание)
};

// Разобранный аутентифицированный запрос (cmd указывает внутрь payload).
struct RpcRequestV1 {
    uint8_t req_id = 0;
    uint32_t counter = 0;
    const uint8_t *cmd = nullptr;
    size_t cmd_len = 0;
};

// Тег запроса: HMAC-SHA256(key, req_id || counter LE || cmd), первые 8 байт.
inline void rpc_auth_tag(const uint8_t key[kRpcAuthKeyLen], uint8_t req_id,
                         uint32_t counter, const uint8_t *cmd, size_t cmd_len,
                         uint8_t tag[kRpcAuthTagLen])
{
    uint8_t head[5];
    head[0] = req_id;
    for (int i = 0; i < 4; ++i) {
        head[1 + i] = static_cast<uint8_t>((counter >> (8 * i)) & 0xFF);
    }
    uint8_t msg[5 + kMaxPayload];
    for (size_t i = 0; i < sizeof head; ++i) {
        msg[i] = head[i];
    }
    for (size_t i = 0; i < cmd_len; ++i) {
        msg[sizeof head + i] = cmd[i];
    }
    uint8_t digest[Sha256::kDigestLen];
    hmac_sha256(key, kRpcAuthKeyLen, msg, sizeof head + cmd_len, digest);
    for (size_t i = 0; i < kRpcAuthTagLen; ++i) {
        tag[i] = digest[i];
    }
}

// Готовит payload v1 RPC_REQUEST (с тегом). Возвращает длину или 0.
inline size_t make_rpc_request_v1(uint8_t *out, size_t cap,
                                  const uint8_t key[kRpcAuthKeyLen],
                                  uint8_t req_id, uint32_t counter,
                                  const char *cmd, size_t cmd_len)
{
    if (out == nullptr || cmd == nullptr || cmd_len == 0 ||
        cmd_len > kMaxPayload - kRpcReqV1HeaderLen ||
        cap < kRpcReqV1HeaderLen + cmd_len) {
        return 0;
    }
    out[0] = req_id;
    for (int i = 0; i < 4; ++i) {
        out[1 + i] = static_cast<uint8_t>((counter >> (8 * i)) & 0xFF);
    }
    uint8_t cmd_bytes[kMaxPayload];
    for (size_t i = 0; i < cmd_len; ++i) {
        cmd_bytes[i] = static_cast<uint8_t>(cmd[i]);
    }
    rpc_auth_tag(key, req_id, counter, cmd_bytes, cmd_len, out + 5);
    for (size_t i = 0; i < cmd_len; ++i) {
        out[kRpcReqV1HeaderLen + i] = cmd_bytes[i];
    }
    return kRpcReqV1HeaderLen + cmd_len;
}

// Проверка payload v1: формат + тег (без anti-replay — см. RpcAuthGate).
// Тег сравнивается constant-time (без раннего выхода по байтам) — правило
// хорошего тона для auth-кода; зеркало: hmac.compare_digest в auth.py.
inline bool auth_tag_equal(const uint8_t *a, const uint8_t *b, size_t len)
{
    uint8_t diff = 0;
    for (size_t i = 0; i < len; ++i) {
        diff = static_cast<uint8_t>(diff | (a[i] ^ b[i]));
    }
    return diff == 0;
}

inline RpcAuthStatus verify_rpc_request_v1(const uint8_t key[kRpcAuthKeyLen],
                                           const uint8_t *data, size_t len,
                                           RpcRequestV1 *out = nullptr)
{
    if (data == nullptr || len <= kRpcReqV1HeaderLen ||
        len > kMaxPayload) {
        return RpcAuthStatus::kBadFormat;
    }
    RpcRequestV1 req;
    req.req_id = data[0];
    req.counter = 0;
    for (int i = 0; i < 4; ++i) {
        req.counter |= static_cast<uint32_t>(data[1 + i]) << (8 * i);
    }
    req.cmd = data + kRpcReqV1HeaderLen;
    req.cmd_len = len - kRpcReqV1HeaderLen;
    uint8_t tag[kRpcAuthTagLen];
    rpc_auth_tag(key, req.req_id, req.counter, req.cmd, req.cmd_len, tag);
    if (!auth_tag_equal(tag, data + 5, kRpcAuthTagLen)) {
        return RpcAuthStatus::kBadTag;
    }
    if (out != nullptr) {
        *out = req;
    }
    return RpcAuthStatus::kOk;
}

// Anti-replay: последний принятый counter на каждого отправителя.
class RpcReplayWindow {
public:
    static constexpr size_t kPeers = 8;

    // true — counter свежий (принят и записан); false — переигрывание.
    bool accept(uint16_t src, uint32_t counter)
    {
        Peer *peer = find(src);
        if (peer == nullptr) {
            peer = alloc(src);
            if (peer == nullptr) {
                return false;
            }
            peer->last_counter = counter;
            return true;
        }
        if (counter <= peer->last_counter) {
            return false;
        }
        peer->last_counter = counter;
        return true;
    }

    void reset() { *this = RpcReplayWindow{}; }

private:
    struct Peer {
        bool used = false;
        uint16_t src = 0;
        uint32_t last_counter = 0;
    };

    Peer *find(uint16_t src)
    {
        for (size_t i = 0; i < kPeers; ++i) {
            if (peers_[i].used && peers_[i].src == src) {
                return &peers_[i];
            }
        }
        return nullptr;
    }

    Peer *alloc(uint16_t src)
    {
        for (size_t i = 0; i < kPeers; ++i) {
            if (!peers_[i].used) {
                peers_[i] = Peer{true, src, 0};
                return &peers_[i];
            }
        }
        return nullptr;
    }

    Peer peers_[kPeers];
};

// Полная проверка RPC-запроса v1: формат + тег + anti-replay. Ключ — PSK
// сети (один на все узлы, задаётся конфигурацией).
class RpcAuthGate {
public:
    void set_key(const uint8_t key[kRpcAuthKeyLen])
    {
        for (size_t i = 0; i < kRpcAuthKeyLen; ++i) {
            key_[i] = key[i];
        }
    }

    // Проверяет запрос от src: kOk — выполнить команду (out заполнен).
    RpcAuthStatus check(uint16_t src, const uint8_t *data, size_t len,
                        RpcRequestV1 *out = nullptr)
    {
        RpcRequestV1 req;
        const RpcAuthStatus st = verify_rpc_request_v1(key_, data, len, &req);
        if (st != RpcAuthStatus::kOk) {
            return st;
        }
        if (!window_.accept(src, req.counter)) {
            return RpcAuthStatus::kReplay;
        }
        if (out != nullptr) {
            *out = req;
        }
        return RpcAuthStatus::kOk;
    }

    RpcReplayWindow &window() { return window_; }

private:
    uint8_t key_[kRpcAuthKeyLen] = {};
    RpcReplayWindow window_;
};

}  // namespace blimp::net
