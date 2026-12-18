#pragma once

// blimpnet: криптографические примитивы для аутентификации RPC (v1):
// SHA-256 (FIPS 180-4) и HMAC-SHA256 (RFC 2104). Спецификация:
// docs/p2p-network.md (раздел «аутентификация RPC»).
//
// Побитовая реализация без таблиц и динамической памяти (прошивка: ядро
// работает с -fno-exceptions -fno-rtti). Тестовые векторы — RFC 4231 и
// NIST FIPS 180-4; кросс-сверка с Python — stdlib hashlib/hmac
// (tools/blimpnet/auth.py).
//
// Назначение — защита RPC-команд от подделки и переигрывания, НЕ шифрование:
// трафик остаётся открытым (см. «Что сознательно не входит в v1»).

#include <cstddef>
#include <cstdint>

namespace blimp::net {

/* ==================== SHA-256 ==================== */

class Sha256 {
public:
    static constexpr size_t kDigestLen = 32;
    static constexpr size_t kBlockSize = 64;

    void init()
    {
        state_[0] = 0x6a09e667u;
        state_[1] = 0xbb67ae85u;
        state_[2] = 0x3c6ef372u;
        state_[3] = 0xa54ff53au;
        state_[4] = 0x510e527fu;
        state_[5] = 0x9b05688cu;
        state_[6] = 0x1f83d9abu;
        state_[7] = 0x5be0cd19u;
        bit_len_ = 0;
        buf_len_ = 0;
    }

    void update(const uint8_t *data, size_t len)
    {
        if (data == nullptr) {
            return;
        }
        for (size_t i = 0; i < len; ++i) {
            buf_[buf_len_++] = data[i];
            if (buf_len_ == kBlockSize) {
                compress(buf_);
                bit_len_ += 512;
                buf_len_ = 0;
            }
        }
    }

    void final(uint8_t out[kDigestLen])
    {
        const uint64_t total_bits = bit_len_ + static_cast<uint64_t>(buf_len_) * 8;
        // Паддинг: 0x80, нули до 56 байт блока, затем длина (64 бит, BE).
        buf_[buf_len_++] = 0x80;
        if (buf_len_ > 56) {
            while (buf_len_ < kBlockSize) {
                buf_[buf_len_++] = 0;
            }
            compress(buf_);
            buf_len_ = 0;
        }
        while (buf_len_ < 56) {
            buf_[buf_len_++] = 0;
        }
        for (int i = 7; i >= 0; --i) {
            buf_[buf_len_++] = static_cast<uint8_t>((total_bits >> (8 * i)) & 0xFF);
        }
        compress(buf_);
        for (size_t i = 0; i < 8; ++i) {
            out[i * 4 + 0] = static_cast<uint8_t>((state_[i] >> 24) & 0xFF);
            out[i * 4 + 1] = static_cast<uint8_t>((state_[i] >> 16) & 0xFF);
            out[i * 4 + 2] = static_cast<uint8_t>((state_[i] >> 8) & 0xFF);
            out[i * 4 + 3] = static_cast<uint8_t>(state_[i] & 0xFF);
        }
    }

private:
    static uint32_t rotr(uint32_t x, uint8_t n)
    {
        return (x >> n) | (x << (32 - n));
    }

    void compress(const uint8_t block[kBlockSize])
    {
        static const uint32_t k[64] = {
            0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u,
            0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
            0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
            0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
            0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
            0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
            0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
            0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
            0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
            0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
            0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u,
            0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
            0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u,
            0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
            0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
            0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
        };
        uint32_t w[64];
        for (size_t i = 0; i < 16; ++i) {
            w[i] = (static_cast<uint32_t>(block[i * 4]) << 24) |
                   (static_cast<uint32_t>(block[i * 4 + 1]) << 16) |
                   (static_cast<uint32_t>(block[i * 4 + 2]) << 8) |
                   static_cast<uint32_t>(block[i * 4 + 3]);
        }
        for (size_t i = 16; i < 64; ++i) {
            const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^
                                (w[i - 15] >> 3);
            const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^
                                (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = state_[0];
        uint32_t b = state_[1];
        uint32_t c = state_[2];
        uint32_t d = state_[3];
        uint32_t e = state_[4];
        uint32_t f = state_[5];
        uint32_t g = state_[6];
        uint32_t h = state_[7];
        for (size_t i = 0; i < 64; ++i) {
            const uint32_t s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            const uint32_t ch = (e & f) ^ (~e & g);
            const uint32_t t1 = h + s1 + ch + k[i] + w[i];
            const uint32_t s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t t2 = s0 + maj;
            h = g;
            g = f;
            f = e;
            e = d + t1;
            d = c;
            c = b;
            b = a;
            a = t1 + t2;
        }
        state_[0] += a;
        state_[1] += b;
        state_[2] += c;
        state_[3] += d;
        state_[4] += e;
        state_[5] += f;
        state_[6] += g;
        state_[7] += h;
    }

    uint32_t state_[8] = {};
    uint64_t bit_len_ = 0;
    size_t buf_len_ = 0;
    uint8_t buf_[kBlockSize] = {};
};

inline void sha256(const uint8_t *data, size_t len, uint8_t out[Sha256::kDigestLen])
{
    Sha256 h;
    h.init();
    h.update(data, len);
    h.final(out);
}

/* ==================== HMAC-SHA256 ==================== */

// HMAC-SHA256 (RFC 2104): key складывается с ipad/opad по блоку 64 Б.
// key_len может быть любым (длинный ключ хэшируется).
inline void hmac_sha256(const uint8_t *key, size_t key_len,
                        const uint8_t *msg, size_t msg_len,
                        uint8_t out[Sha256::kDigestLen])
{
    uint8_t k0[Sha256::kBlockSize] = {};
    if (key_len > Sha256::kBlockSize) {
        sha256(key, key_len, k0);
    } else {
        for (size_t i = 0; i < key_len; ++i) {
            k0[i] = key[i];
        }
    }
    uint8_t pad[Sha256::kBlockSize];
    Sha256 inner;
    inner.init();
    for (size_t i = 0; i < Sha256::kBlockSize; ++i) {
        pad[i] = static_cast<uint8_t>(k0[i] ^ 0x36);
    }
    inner.update(pad, sizeof pad);
    inner.update(msg, msg_len);
    uint8_t inner_digest[Sha256::kDigestLen];
    inner.final(inner_digest);

    Sha256 outer;
    outer.init();
    for (size_t i = 0; i < Sha256::kBlockSize; ++i) {
        pad[i] = static_cast<uint8_t>(k0[i] ^ 0x5c);
    }
    outer.update(pad, sizeof pad);
    outer.update(inner_digest, sizeof inner_digest);
    outer.final(out);
}

}  // namespace blimp::net
