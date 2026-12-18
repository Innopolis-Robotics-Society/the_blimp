#pragma once

// blimpnet: адаптер «MAVLink внутри» — байты MAVLink-потока поверх сообщений
// TELEMETRY (0x10). Спецификация: docs/p2p-network.md: «Прикладные протоколы
// (MAVLink-байты, UWB-сэмплы) кладутся в payload с соответствующим типом
// (напр. 0x10 с префиксом-подтипом) — blimpnet не разбирает содержимое».
//
// Мост FC ↔ сеть (задача «UART FC ↔ esp1»):
//   - наружу: кусок исходящего MAVLink-потока (телеметрия FC) оборачивается в
//     TELEMETRY-сообщение; кусок длиннее 240 Б идёт фрагментацией (net_frag,
//     до kMaxMavlinkChunkLen — см. ниже);
//   - внутрь: TELEMETRY с подтипом MAVLink разворачивается обратно в поток и
//     отдаётся колбэку (в mavlink::Link интеграционный слой);
//   - service-сообщения (PING -> PONG и т.п.) потребляет NodeApp; всё
//     доставленное считается в Stats и попадает в уведомление RxNotice
//     (наблюдаемость: статус/счётчики наружу).
//
// Чистое ядро: без HAL/POSIX/stdio/динамики. Кто парсит MAVLink и что делать
// с событиями — решает интеграционный слой (колбэк).

#include "core/net/net_node.hpp"

namespace blimp::net {

// Подтипы payload TELEMETRY (0x10): первый байт payload.
constexpr uint8_t kTelemetryMavlink = 0x01;  // кусок MAVLink-потока

// Практический предел куска MAVLink в TELEMETRY: сборка фрагментов ограничена
// ЧЕТЫРЬМЯ фрагментами (948 Б payload = 4 * kFragChunkSize) из-за латентного
// бага net_frag (сообщения 949..1024 Б не собираются на приёмнике; фикс —
// отдельная задача, см. handoff-uart-fc-esp-2026-12-12 «Ловушки» №5).
// API отвергает большие куски, чтобы не было молчаливого пути
// «принято send_mavlink -> не доставлено приёмнику».
constexpr size_t kMaxMavlinkChunkLen = 4 * kFragChunkSize - 1;  // 947 (байт подтипа)

// Оборачивает кусок MAVLink-потока в payload TELEMETRY-сообщения:
// [подтип][байты...]. 0 — не влезло (пусто / cap / > kMaxMavlinkChunkLen).
inline size_t make_mavlink_payload(uint8_t *out, size_t cap,
                                   const uint8_t *bytes, size_t len)
{
    if (out == nullptr || bytes == nullptr || len == 0 ||
        len > kMaxMavlinkChunkLen || cap < 1 + len) {
        return 0;
    }
    out[0] = kTelemetryMavlink;
    for (size_t i = 0; i < len; ++i) {
        out[1 + i] = bytes[i];
    }
    return 1 + len;
}

// Разворачивает payload TELEMETRY: подтип должен быть kTelemetryMavlink.
// chunk/chunk_len указывают внутрь data (валидны, пока валиден data).
inline bool parse_mavlink_payload(const uint8_t *data, size_t len,
                                  const uint8_t *&chunk, size_t &chunk_len)
{
    if (data == nullptr || len < 2 || data[0] != kTelemetryMavlink) {
        return false;
    }
    chunk = data + 1;
    chunk_len = len - 1;
    return true;
}

// Мост FC ↔ blimpnet поверх Router + NodeApp (обвязка интеграционного слоя:
// суперцикл только подаёт байты и время, см. AGENTS.md).
class MavlinkBridge {
public:
    // Счётчики моста (тесты/диагностика).
    struct Stats {
        uint32_t tx_msgs = 0;    // TELEMETRY-сообщений уведено в сеть
        uint32_t tx_bytes = 0;   // байт MAVLink уведено
        uint32_t tx_failed = 0;  // отказы send (длина/нет места)
        uint32_t rx_msgs = 0;    // TELEMETRY с MAVLink принято
        uint32_t rx_bytes = 0;   // байт MAVLink принято
        uint32_t rx_service = 0; // потреблено NodeApp (PING и т.п.)
        uint32_t rx_other = 0;   // прочие доставленные сообщения
    };

    // Уведомление о приёме (наблюдаемость): накапливается между вызовами
    // take_rx_notice() — интеграционный слой периодически забирает и логирует.
    struct RxNotice {
        uint32_t count = 0;
        uint16_t last_src = 0;
        uint8_t last_type = 0;
    };

    // Кусок входящего MAVLink-потока (данные валидны только на время вызова).
    using MavlinkSinkFn = void (*)(void *ctx, const uint8_t *bytes, size_t len);

    MavlinkBridge(Router &router, NodeApp &app) : router_(router), app_(app) {}

    void set_mavlink_sink(MavlinkSinkFn fn, void *ctx)
    {
        sink_fn_ = fn;
        sink_ctx_ = ctx;
    }

    // Кусок исходящего MAVLink-потока -> TELEMETRY-сообщение (best-effort).
    // len <= kMaxMavlinkChunkLen (947); длиннее kMaxPayload идёт фрагментацией.
    // Возвращает seq сообщения или kSeqInvalid.
    uint16_t send_mavlink(const uint8_t *bytes, size_t len,
                          uint16_t dst = kNodeBroadcast)
    {
        uint8_t payload[kMaxMavlinkChunkLen + 1];
        const size_t n = make_mavlink_payload(payload, sizeof payload, bytes, len);
        if (n == 0) {
            ++stats_.tx_failed;
            return kSeqInvalid;
        }
        const uint16_t seq = router_.send_long(dst, kMsgTelemetry, payload, n);
        if (seq == kSeqInvalid) {
            ++stats_.tx_failed;
            return kSeqInvalid;
        }
        ++stats_.tx_msgs;
        stats_.tx_bytes += len;
        return seq;
    }

    // DeliverFn роутера: router.set_deliver(&MavlinkBridge::deliver_fn, bridge).
    static void deliver_fn(void *ctx, const Message &msg)
    {
        static_cast<MavlinkBridge *>(ctx)->on_message(msg);
    }

    // Обработка доставленного сообщения: service -> NodeApp (PING -> PONG и
    // т.п.); TELEMETRY с MAVLink -> колбэку. Всё учитывается в stats и
    // уведомлении (src/type последнего).
    void on_message(const Message &msg)
    {
        notice_.count += 1;
        notice_.last_src = msg.src;
        notice_.last_type = msg.type;

        if (app_.on_message(msg)) {
            ++stats_.rx_service;
            return;
        }
        if (msg.type == kMsgTelemetry) {
            const uint8_t *chunk = nullptr;
            size_t chunk_len = 0;
            if (parse_mavlink_payload(msg.data, msg.len, chunk, chunk_len)) {
                ++stats_.rx_msgs;
                stats_.rx_bytes += chunk_len;
                if (sink_fn_ != nullptr) {
                    sink_fn_(sink_ctx_, chunk, chunk_len);
                }
                return;
            }
        }
        ++stats_.rx_other;
    }

    // Забрать накопленное уведомление о приёме (сбрасывает счётчик).
    RxNotice take_rx_notice()
    {
        const RxNotice n = notice_;
        notice_ = RxNotice{};
        return n;
    }

    const Stats &stats() const { return stats_; }

private:
    Router &router_;
    NodeApp &app_;
    MavlinkSinkFn sink_fn_ = nullptr;
    void *sink_ctx_ = nullptr;
    Stats stats_;
    RxNotice notice_;
};

}  // namespace blimp::net
