#pragma once

// Возвратный канал «PC-нода ↔ FC» поверх blimpnet RPC (типы 0x06/0x07,
// docs/p2p-network.md «RPC: удалённая консоль»).
//
// Контекст (handoff-fc-configurator «Ловушки»): узел-шлюз esp1 печатает в
// свою консоль ТОЛЬКО текст ответов RPC (команда `ask`) — payload входящих
// TELEMETRY в консоль не попадают, а режим `bridge` консоли уходит в ESP-NOW
// и FC не достигает. Единственный канал «FC -> PC» через такой шлюз —
// RPC_RESPONSE, поэтому исходящий MAVLink-поток FC (телеметрия и ответы на
// команды) накапливается здесь и выдаётся hex-текстом в ответ на RPC_REQUEST:
//
//   "x [<hex>]" — (опционально) hex -> входящий MAVLink-поток (sink, тот же
//                 путь, что unwrap TELEMETRY у net_mavlink_bridge); ответ —
//                 hex накопленного исходящего потока (не больше kPullMaxBytes
//                 за ответ; остаток — следующим запросом). Пустой ответ —
//                 "\n" (строка всегда завершена: шлюз печатает её как есть,
//                 строка однозначно отличается от служебных строк консоли).
//   "stat"      — счётчики туннеля: "req R push P resp S pull L drop D\n".
//
// Ответ — ВСЕГДА ОДИН КАДР (payload <= kMaxPayload): send() без фрагментации.
// Причина (железо): TX-кольцо uart2 — 512 Б (uart_stm32.hpp), а фрагменты
// send_long уходят одним всплеском и КАЛЁЧУТСЯ кольцом (Stm32Uart::write
// пишет сколько влезло — trap №6 handoff-uart-fc-esp): многофрагментные
// ответы теряли фрагменты и опрос уходил в таймауты 3 с. Один кадр уходит
// всегда целиком (round-trip ~60-110 мс проверено на стенде).

#include "core/net/net_node.hpp"

#include <cstddef>
#include <cstdint>

namespace blimp::mavlink {

class MavlinkTunnel {
public:
    // Кольцо исходящего потока. При переполнении отбрасываются самые старые
    // ЦЕЛЫЕ куски (границы push = границы кадров encode_due): поток не рвётся
    // посередине кадра — иначе парсер приёмника теряет кадр целиком.
    static constexpr size_t kTxRingSize = 2048;

    // Срочная очередь ответов (COMMAND_ACK/PARAM_VALUE/STATUSTEXT): эти кадры
    // — ответы на запросы и не должны проигрывать гонку с потоком телеметрии
    // при выдаче (кадры MAVLink независимы — порядок между кадрами не важен).
    // Размер — как у потока: список PARAM_VALUE (23 кадра ~1 КБ) не должен
    // терять кадры при опросе.
    static constexpr size_t kUrgentRingSize = kTxRingSize;

    // Сколько байт исходящего потока уходит одним ответом. Ответ — один кадр
    // MAVLink (см. докстринг: TX-кольцо 512 Б не терпит всплесков фрагментов):
    // payload = 2 (заголовок RPC) + 2*kPullMaxBytes (hex) + 1 ('\n') = 239.
    static constexpr size_t kPullMaxBytes = 118;

    // Кусок входящего MAVLink-потока (данные валидны только на время вызова).
    using SinkFn = void (*)(void *ctx, const uint8_t *bytes, size_t len);

    // Счётчики туннеля (диагностика; ответ команды "stat").
    struct Stats {
        uint32_t rx_requests = 0;   // RPC_REQUEST принято
        uint32_t rx_push_bytes = 0; // байт входящего потока из запросов
        uint32_t tx_responses = 0;  // RPC_RESPONSE отправлено
        uint32_t tx_pull_bytes = 0; // байт исходящего потока выдано
        uint32_t dropped = 0;       // байт отброшено при переполнении кольца
    };

    explicit MavlinkTunnel(net::Router &router) : router_(router)
    {
        urgent_.cap = kUrgentRingSize;
    }

    void set_sink(SinkFn fn, void *ctx)
    {
        sink_fn_ = fn;
        sink_ctx_ = ctx;
    }

    // Кусок исходящего MAVLink-потока (телеметрия/ответы link.encode_due).
    // len может быть больше кольца — тогда остаётся ХВОСТ (самое новое).
    void push(const uint8_t *bytes, size_t len)
    {
        if (bytes == nullptr || len == 0) {
            return;
        }
        if (is_response_frame(bytes, len)) {
            urgent_.push(bytes, len, stats_);
            return;
        }
        bulk_.push(bytes, len, stats_);
    }

    // RPC_REQUEST из deliver-колбэка роутера: выполняет команду и шлёт
    // RPC_RESPONSE отправителю (msg.data валиден только на время вызова).
    void on_rpc_request(const net::Message &msg)
    {
        uint8_t req_id = 0;
        const uint8_t *cmd = nullptr;
        size_t cmd_len = 0;
        if (!net::parse_rpc_request(msg.data, msg.len, req_id, cmd, cmd_len)) {
            return;
        }
        ++stats_.rx_requests;

        // Ответ: однострочный текст (hex или "stat"/"err ...") + '\n'.
        // Строго ОДИН кадр MAVLink: 2 + 2*kPullMaxBytes + 1 = 239 <= 240.
        uint8_t payload[net::kRpcRespHeaderLen + 2 * kPullMaxBytes + 1];
        uint8_t text[2 * kPullMaxBytes + 1];
        size_t text_len = 0;
        uint8_t status = 0;

        if (cmd_len >= 1 && cmd[0] == 'x' && (cmd_len == 1 || cmd[1] == ' ')) {
            if (cmd_len > 2) {
                const uint8_t *hex = cmd + 2;
                const size_t hex_len = cmd_len - 2;
                uint8_t decoded[kPullMaxBytes];
                const size_t n = hex_decode(decoded, sizeof decoded, hex,
                                            hex_len);
                if (n == 0) {
                    status = 1;
                    text_len = copy_text(text, sizeof text, "err hex\n");
                } else {
                    stats_.rx_push_bytes += n;
                    if (sink_fn_ != nullptr) {
                        sink_fn_(sink_ctx_, decoded, n);
                    }
                }
            }
            if (status == 0) {
                text_len = pull_hex(text, sizeof text);
            }
        } else if (cmd_len == 4 && cmd[0] == 's' && cmd[1] == 't' &&
                   cmd[2] == 'a' && cmd[3] == 't') {
            text_len = stat_text(text, sizeof text);
        } else {
            status = 1;
            text_len = copy_text(text, sizeof text, "err unknown\n");
        }

        const size_t n = net::make_rpc_response(payload, sizeof payload,
                                                req_id, status, text,
                                                text_len);
        if (n == 0) {
            return;
        }
        // send_long при n <= kMaxPayload — это send() без фрагментации
        // (контракт net_router.hpp): один кадр уходит в TX-кольцо целиком.
        if (router_.send_long(msg.src, net::kMsgRpcResponse, payload, n,
                              true) != net::kSeqInvalid) {
            ++stats_.tx_responses;
        }
    }

    const Stats &stats() const { return stats_; }

    // Байты в кольцах (диагностика).
    size_t pending() const { return bulk_.fill + urgent_.fill; }

private:
    // Лента кольца: drop-oldest ЦЕЛЫМИ кусками (границы push).
    struct Lane {
        uint8_t ring[kTxRingSize] = {};
        bool first[kTxRingSize] = {};
        size_t head = 0;
        size_t fill = 0;
        size_t cap = kTxRingSize;
        uint32_t dropped = 0;

        void push(const uint8_t *bytes, size_t len, Stats &stats)
        {
            if (len > cap) {
                dropped += len - cap;
                stats.dropped += len - cap;
                bytes += len - cap;
                len = cap;
            }
            while (fill + len > cap) {
                size_t drop = 1;
                while (drop < fill && !first[(head + drop) % cap]) {
                    ++drop;
                }
                head = (head + drop) % cap;
                fill -= drop;
                dropped += drop;
                stats.dropped += drop;
            }
            for (size_t i = 0; i < len; ++i) {
                const size_t pos = (head + fill) % cap;
                first[pos] = (i == 0);
                ring[pos] = bytes[i];
                ++fill;
            }
        }

        size_t drain(uint8_t *out, size_t max_n)
        {
            const size_t n = fill < max_n ? fill : max_n;
            for (size_t i = 0; i < n; ++i) {
                out[i] = ring[(head + i) % cap];
            }
            head = (head + n) % cap;
            fill -= n;
            return n;
        }
    };

    // Ответный кадр (команды/параметры/диагностика) — в срочную ленту.
    static bool is_response_frame(const uint8_t *bytes, size_t len)
    {
        if (len < 10 || bytes[0] != kMavlinkStx) {
            return false;
        }
        const uint32_t msgid = static_cast<uint32_t>(bytes[7]) |
                               (static_cast<uint32_t>(bytes[8]) << 8) |
                               (static_cast<uint32_t>(bytes[9]) << 16);
        return msgid == kMsgIdParamValue || msgid == kMsgIdCommandAck ||
               msgid == kMsgIdStatustext;
    }

    // msgid MAVLink (общий диалект) для классификации ответов; magic — 0xFD
    // (не имя MAVLINK_STX: это макрос сгенерированного стека).
    static constexpr uint32_t kMsgIdParamValue = 22;
    static constexpr uint32_t kMsgIdCommandAck = 77;
    static constexpr uint32_t kMsgIdStatustext = 253;
    static constexpr uint8_t kMavlinkStx = 0xFD;

    // Выдать накопленный поток hex-текстом + '\n'; возвращает длину текста.
    // Срочная лента выдаётся первой.
    size_t pull_hex(uint8_t *out, size_t cap)
    {
        size_t n = 0;
        n += urgent_.drain(out, kPullMaxBytes);
        n += bulk_.drain(out + n, kPullMaxBytes - n);
        if (cap < 2 * n + 1) {
            n = (cap - 1) / 2;
        }
        static const char kHex[] = "0123456789abcdef";
        // Кодирование на месте (hex вдвое длиннее — идём с хвоста).
        for (size_t i = n; i > 0; --i) {
            const uint8_t b = out[i - 1];
            out[2 * i - 2] = static_cast<uint8_t>(kHex[b >> 4]);
            out[2 * i - 1] = static_cast<uint8_t>(kHex[b & 0x0F]);
        }
        out[2 * n] = '\n';
        stats_.tx_pull_bytes += n;
        return 2 * n + 1;
    }

    // "req R push P resp S pull L drop D\n" (числа — десятичные, без stdio).
    size_t stat_text(uint8_t *out, size_t cap)
    {
        const uint32_t vals[5] = {
            stats_.rx_requests, stats_.rx_push_bytes, stats_.tx_responses,
            stats_.tx_pull_bytes, stats_.dropped,
        };
        static const char *kKeys[5] = {"req ", " push ", " resp ", " pull ",
                                       " drop "};
        size_t len = 0;
        for (size_t i = 0; i < 5; ++i) {
            len = append_text(out, cap, len, kKeys[i]);
            len = append_u32(out, cap, len, vals[i]);
        }
        if (len < cap) {
            out[len++] = '\n';
        }
        return len;
    }

    static size_t copy_text(uint8_t *out, size_t cap, const char *s)
    {
        return append_text(out, cap, 0, s);
    }

    static size_t append_text(uint8_t *out, size_t cap, size_t len,
                              const char *s)
    {
        for (size_t i = 0; s[i] != '\0' && len < cap; ++i) {
            out[len++] = static_cast<uint8_t>(s[i]);
        }
        return len;
    }

    static size_t append_u32(uint8_t *out, size_t cap, size_t len, uint32_t v)
    {
        char digits[10];
        size_t n = 0;
        do {
            digits[n++] = static_cast<char>('0' + (v % 10));
            v /= 10;
        } while (v != 0);
        while (n > 0 && len < cap) {
            out[len++] = static_cast<uint8_t>(digits[--n]);
        }
        return len;
    }

    // Hex (малые буквы) -> байты; 0 — нечётная длина/нечёткий символ/не влезло.
    static size_t hex_decode(uint8_t *out, size_t cap, const uint8_t *hex,
                             size_t hex_len)
    {
        if (hex_len % 2 != 0 || hex_len / 2 > cap) {
            return 0;
        }
        for (size_t i = 0; i < hex_len; i += 2) {
            const int hi = hex_digit(hex[i]);
            const int lo = hex_digit(hex[i + 1]);
            if (hi < 0 || lo < 0) {
                return 0;
            }
            out[i / 2] = static_cast<uint8_t>((hi << 4) | lo);
        }
        return hex_len / 2;
    }

    static int hex_digit(uint8_t c)
    {
        if (c >= '0' && c <= '9') {
            return c - '0';
        }
        if (c >= 'a' && c <= 'f') {
            return c - 'a' + 10;
        }
        return -1;
    }

    net::Router &router_;
    SinkFn sink_fn_ = nullptr;
    void *sink_ctx_ = nullptr;
    Lane urgent_;
    Lane bulk_;
    Stats stats_;
};

}  // namespace blimp::mavlink
