#pragma once

// blimpnet: служебная логика узла над роутером — HELLO-маяк по расписанию,
// авто-ответ PING -> PONG, CHANNEL_SWITCH и time sync (v1, мастер/слейв).
// Общая для FC, ESP и базы. Спецификация: docs/p2p-network.md (типы 0x01..0x09).
//
// ECHO (0x7E) здесь НЕ обрабатывается: авто-эхо зациклилось бы (ответ
// потребляется отправителем и порождает новый запрос) — ECHO ведёт
// приложение (консоль/тесты).
//
// Чистое ядро: без HAL/динамики. Время передаётся снаружи (tick) —
// те же контракты, что у Router::tick (монотонные мс, wraparound учтён).

#include "core/net/net_router.hpp"
#include "core/net/net_timesync.hpp"

namespace blimp::net {

/* ==================== CHANNEL_SWITCH (0x05) ==================== */

// Координация канала транспорта (ESP-NOW/Wi-Fi): все узлы переключаются
// синхронно, иначе сеть расколется. Payload:
//   [0]   channel   (1..13)
//   [1..2] delay_ms (u16 LE) — переключиться через delay_ms ПОСЛЕ ПРИЁМА
// Broadcast-сообщение, форвардится обычным flood; узлом потребляется
// (приложению не доставляется). Передатчик повторяет сообщение несколько
// раз (best-effort); получившие несколько копий переключаются по первой.

constexpr size_t kChannelSwitchLen = 3;

inline size_t make_channel_switch(uint8_t *out, size_t cap, uint8_t channel,
                                  uint16_t delay_ms)
{
    if (out == nullptr || cap < kChannelSwitchLen || channel < 1 ||
        channel > 13) {
        return 0;
    }
    out[0] = channel;
    out[1] = static_cast<uint8_t>(delay_ms & 0xFF);
    out[2] = static_cast<uint8_t>(delay_ms >> 8);
    return kChannelSwitchLen;
}

inline bool parse_channel_switch(const uint8_t *data, size_t len,
                                 uint8_t &channel, uint16_t &delay_ms)
{
    if (data == nullptr || len != kChannelSwitchLen || data[0] < 1 ||
        data[0] > 13) {
        return false;
    }
    channel = data[0];
    delay_ms = static_cast<uint16_t>(data[1] | (data[2] << 8));
    return true;
}

/* ==================== RPC (0x06/0x07): удалённая консоль ==================== */

// Полный контроль узла через сеть: узел выполняет команду СВОЕЙ консоли и
// возвращает текстовый ответ. Ответ длиннее одного кадра уходит через
// send_long (фрагментация, до kMaxMessageLen). Схема payload:
//   REQUEST  (0x06): [0] req_id u8; [1..] команда (текст)
//   RESPONSE (0x07): [0] req_id u8; [1] status u8 (0 = ok); [2..] текст ответа
// Ответ — унинкаст инициатору (эхо req_id для сопоставления).

constexpr size_t kRpcReqHeaderLen = 1;
constexpr size_t kRpcRespHeaderLen = 2;

inline size_t make_rpc_request(uint8_t *out, size_t cap, uint8_t req_id,
                               const char *cmd, size_t cmd_len)
{
    if (out == nullptr || cmd == nullptr || cmd_len == 0 ||
        cap < kRpcReqHeaderLen + cmd_len ||
        kRpcReqHeaderLen + cmd_len > kMaxPayload) {
        return 0;
    }
    out[0] = req_id;
    for (size_t i = 0; i < cmd_len; ++i) {
        out[kRpcReqHeaderLen + i] = static_cast<uint8_t>(cmd[i]);
    }
    return kRpcReqHeaderLen + cmd_len;
}

inline bool parse_rpc_request(const uint8_t *data, size_t len, uint8_t &req_id,
                              const uint8_t *&cmd, size_t &cmd_len)
{
    if (data == nullptr || len <= kRpcReqHeaderLen) {
        return false;
    }
    req_id = data[0];
    cmd = data + kRpcReqHeaderLen;
    cmd_len = len - kRpcReqHeaderLen;
    return true;
}

inline size_t make_rpc_response(uint8_t *out, size_t cap, uint8_t req_id,
                                uint8_t status, const uint8_t *text,
                                size_t text_len)
{
    if (out == nullptr || (text == nullptr && text_len > 0) ||
        cap < kRpcRespHeaderLen + text_len) {
        return 0;
    }
    out[0] = req_id;
    out[1] = status;
    for (size_t i = 0; i < text_len; ++i) {
        out[kRpcRespHeaderLen + i] = text[i];
    }
    return kRpcRespHeaderLen + text_len;
}

inline bool parse_rpc_response(const uint8_t *data, size_t len, uint8_t &req_id,
                               uint8_t &status, const uint8_t *&text,
                               size_t &text_len)
{
    if (data == nullptr || len < kRpcRespHeaderLen) {
        return false;
    }
    req_id = data[0];
    status = data[1];
    text = data + kRpcRespHeaderLen;
    text_len = len - kRpcRespHeaderLen;
    return true;
}

class NodeApp {
public:
    struct Config {
        uint8_t role = 0;              // роль узла (в HELLO)
        uint8_t app_ver = 0;           // версия прошивки (в HELLO)
        uint32_t hello_period_ms = 5000;
        // Time sync (v1, net_timesync.hpp): kNodeBroadcast — выключено;
        // == node id этого узла — я мастер (отвечаю на запросы); иначе —
        // слейв: опрашиваю time_master_id раз в time_sync_period_ms.
        uint16_t time_master_id = kNodeBroadcast;
        uint32_t time_sync_period_ms = 1000;
    };

    NodeApp(Router &router, const Config &cfg) : router_(router), cfg_(cfg) {}

    // Колбэк CHANNEL_SWITCH: узел должен переключить канал транспорта на
    // channel через delay_ms после приёма (реализация — интеграционный слой).
    using ChannelSwitchFn =
        void (*)(void *ctx, uint8_t channel, uint16_t delay_ms);

    void set_channel_switch(ChannelSwitchFn fn, void *ctx)
    {
        ch_fn_ = fn;
        ch_ctx_ = ctx;
    }

    // Обработка доставленного сообщения. true — сообщение потреблено
    // (service-сообщение, ответ отправлен); false — приложению.
    // Данные msg.data валидны только на время вызова (send копирует).
    bool on_message(const Message &msg)
    {
        if (msg.type == kMsgPing) {
            // Ответ — в версии запроса (смежные сети v0/v1).
            router_.send(msg.src, kMsgPong, msg.data, msg.len, false,
                         msg.version);
            return true;
        }
        if (msg.type == kMsgChannelSwitch) {
            uint8_t channel = 0;
            uint16_t delay_ms = 0;
            if (ch_fn_ != nullptr &&
                parse_channel_switch(msg.data, msg.len, channel, delay_ms)) {
                ch_fn_(ch_ctx_, channel, delay_ms);
            }
            return true;  // потребляется узлом, приложению не доставляется
        }
        if (msg.type == kMsgTimeSyncReq && is_time_master()) {
            uint32_t t1 = 0;
            if (parse_time_sync_request(msg.data, msg.len, t1)) {
                uint8_t buf[kTimeSyncRespLen];
                // t2/t3 — время узла на момент приёма/ответа (шаг tick).
                const size_t n = make_time_sync_response(
                    buf, sizeof buf, t1, now_ms_, now_ms_);
                router_.send(msg.src, kMsgTimeSyncResp, buf, n, false,
                             msg.version);
            }
            return true;  // потребляется узлом (служебное)
        }
        if (msg.type == kMsgTimeSyncResp && is_time_slave()) {
            time_sync_.on_response(msg.data, msg.len, now_ms_);
            return true;  // потребляется узлом (служебное)
        }
        return false;
    }

    // Отправка HELLO по расписанию: первый — сразу при первом tick(),
    // дале — раз в hello_period_ms. Слайв time sync — запрос к мастеру
    // раз в time_sync_period_ms. true — отправлено хоть что-то.
    bool tick(uint32_t now_ms)
    {
        now_ms_ = now_ms;
        bool sent = false;
        if (!started_ || now_ms - last_hello_ms_ >= cfg_.hello_period_ms) {
            started_ = true;
            last_hello_ms_ = now_ms;
            sent = router_.send_hello(cfg_.role, cfg_.app_ver) != kSeqInvalid;
        }
        if (is_time_slave() &&
            (!sync_started_ ||
             now_ms - last_sync_req_ms_ >= cfg_.time_sync_period_ms)) {
            sync_started_ = true;
            last_sync_req_ms_ = now_ms;
            uint8_t buf[kTimeSyncReqLen];
            const size_t n = time_sync_.make_request(buf, sizeof buf, now_ms);
            if (n > 0) {
                sent = router_.send(cfg_.time_master_id, kMsgTimeSyncReq, buf,
                                    n) != kSeqInvalid || sent;
            }
        }
        return sent;
    }

    void set_role(uint8_t role) { cfg_.role = role; }
    void set_app_ver(uint8_t ver) { cfg_.app_ver = ver; }
    const Config &config() const { return cfg_; }

    // Клиент синхронизации времени (слейв); у мастера offset == 0.
    const TimeSyncClient &time_sync() const { return time_sync_; }

    bool is_time_master() const
    {
        return cfg_.time_master_id != kNodeBroadcast &&
               cfg_.time_master_id == router_.node_id();
    }

    bool is_time_slave() const
    {
        return cfg_.time_master_id != kNodeBroadcast &&
               cfg_.time_master_id != router_.node_id();
    }

private:
    Router &router_;
    Config cfg_;
    uint32_t now_ms_ = 0;
    uint32_t last_hello_ms_ = 0;
    bool started_ = false;
    uint32_t last_sync_req_ms_ = 0;
    bool sync_started_ = false;
    TimeSyncClient time_sync_;
    ChannelSwitchFn ch_fn_ = nullptr;
    void *ch_ctx_ = nullptr;
};

}  // namespace blimp::net
