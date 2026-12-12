#pragma once

// blimpnet: синхронизация времени узлов (v1). Спецификация:
// docs/p2p-network.md (раздел «time sync»).
//
// Модель: мастер/слейв (мастер — узел с time_master_id == его node id).
// Двухсторонний обмен (в духе NTP, одна пара запрос/ответ):
//   TIME_SYNC_REQ  (0x08): [0..3] t1 u32 LE — часы слейва при отправке;
//   TIME_SYNC_RESP (0x09): [0..3] t1 (эхо), [4..7] t2 — часы мастера при
//                          приёме запроса, [8..11] t3 — при отправке ответа.
// Слейв на приёме (t4 — его часы) считает:
//   offset = ((t2-t1) + (t3-t4)) / 2   (мастер минус слейв)
//   delay  = (t4-t1) - (t3-t2)         (RTT минус обработка мастера)
// Сетевое время: network_time(local) = local + offset (wraparound u32 мс).
//
// Точность: ~delay/2 + шаг tick (мс). Обработка рассинхрона:
//   - образцы с delay > kMaxDelayMs отбрасываются (outlier);
//   - ответ с чужим/устаревшим t1 отбрасывается (сопоставление с запросом);
//   - без свежих образцов дольше kStaleMs — is_synced() == false
//     (рассинхрон: приложение не полагается на сетевое время);
//   - скачок offset > kStepThresholdMs — «шаг» (step_count++, offset
//     переключается немедленно: сетевое время считается при чтении, физические
//     часы не трогаются).
//
// Чистое ядро: без HAL/динамики; время передаётся снаружи (local_now_ms).

#include "core/net/net_types.hpp"

namespace blimp::net {

/* ==================== Payload TIME_SYNC_* ==================== */

constexpr size_t kTimeSyncReqLen = 4;
constexpr size_t kTimeSyncRespLen = 12;

inline size_t make_time_sync_request(uint8_t *out, size_t cap, uint32_t t1)
{
    if (out == nullptr || cap < kTimeSyncReqLen) {
        return 0;
    }
    for (int i = 0; i < 4; ++i) {
        out[i] = static_cast<uint8_t>((t1 >> (8 * i)) & 0xFF);
    }
    return kTimeSyncReqLen;
}

inline bool parse_time_sync_request(const uint8_t *data, size_t len,
                                    uint32_t &t1)
{
    if (data == nullptr || len != kTimeSyncReqLen) {
        return false;
    }
    t1 = 0;
    for (int i = 0; i < 4; ++i) {
        t1 |= static_cast<uint32_t>(data[i]) << (8 * i);
    }
    return true;
}

inline size_t make_time_sync_response(uint8_t *out, size_t cap, uint32_t t1,
                                      uint32_t t2, uint32_t t3)
{
    if (out == nullptr || cap < kTimeSyncRespLen) {
        return 0;
    }
    const uint32_t v[3] = {t1, t2, t3};
    for (int k = 0; k < 3; ++k) {
        for (int i = 0; i < 4; ++i) {
            out[k * 4 + i] = static_cast<uint8_t>((v[k] >> (8 * i)) & 0xFF);
        }
    }
    return kTimeSyncRespLen;
}

inline bool parse_time_sync_response(const uint8_t *data, size_t len,
                                     uint32_t &t1, uint32_t &t2, uint32_t &t3)
{
    if (data == nullptr || len != kTimeSyncRespLen) {
        return false;
    }
    uint32_t v[3] = {0, 0, 0};
    for (int k = 0; k < 3; ++k) {
        for (int i = 0; i < 4; ++i) {
            v[k] |= static_cast<uint32_t>(data[k * 4 + i]) << (8 * i);
        }
    }
    t1 = v[0];
    t2 = v[1];
    t3 = v[2];
    return true;
}

/* ==================== Клиент синхронизации (слейв) ==================== */

class TimeSyncClient {
public:
    static constexpr uint32_t kMaxDelayMs = 100;       // outlier: RTT выше — мимо
    static constexpr uint32_t kStaleMs = 10000;        // рассинхрон без образцов
    static constexpr int32_t kStepThresholdMs = 1000;  // скачок offset -> step

    // Готовит TIME_SYNC_REQ с t1 = local_now_ms (запоминается для проверки
    // ответа). Возвращает длину payload или 0 (cap мало).
    size_t make_request(uint8_t *out, size_t cap, uint32_t local_now_ms)
    {
        const size_t n = make_time_sync_request(out, cap, local_now_ms);
        if (n > 0) {
            pending_t1_ = local_now_ms;
            pending_ = true;
        }
        return n;
    }

    // Обработка TIME_SYNC_RESP в момент local_now_ms. false — образец
    // отклонён (чужой/устаревший t1, неверный формат, outlier по delay).
    bool on_response(const uint8_t *data, size_t len, uint32_t local_now_ms)
    {
        uint32_t t1 = 0;
        uint32_t t2 = 0;
        uint32_t t3 = 0;
        if (!parse_time_sync_response(data, len, t1, t2, t3)) {
            ++rejects_;
            return false;
        }
        if (!pending_ || t1 != pending_t1_) {
            ++rejects_;  // не на наш запрос (повтор/подделка/устаревший)
            return false;
        }
        pending_ = false;
        const uint32_t t4 = local_now_ms;
        const int32_t d1 = static_cast<int32_t>(t4 - t1);  // RTT слейва
        const int32_t d2 = static_cast<int32_t>(t3 - t2);  // обработка мастера
        const int32_t delay = d1 - d2;
        if (delay < 0 || static_cast<uint32_t>(delay) > kMaxDelayMs) {
            ++rejects_;
            return false;
        }
        const int32_t offset =
            (static_cast<int32_t>(t2 - t1) + static_cast<int32_t>(t3 - t4)) / 2;
        if (synced_ && diff(offset, offset_ms_) > kStepThresholdMs) {
            ++steps_;  // рассинхрон: скачок — переключаемся «шагом»
        }
        offset_ms_ = offset;
        synced_ = true;
        last_sample_ms_ = local_now_ms;
        ++samples_;
        return true;
    }

    // Синхронизирован ли узел: есть свежие образцы (не старше kStaleMs).
    bool is_synced(uint32_t local_now_ms) const
    {
        return synced_ &&
               static_cast<uint32_t>(local_now_ms - last_sample_ms_) <= kStaleMs;
    }

    // Сетевое время (мс, wraparound u32): local + offset до мастера.
    uint32_t network_time(uint32_t local_now_ms) const
    {
        return local_now_ms + static_cast<uint32_t>(offset_ms_);
    }

    int32_t offset_ms() const { return offset_ms_; }
    uint32_t step_count() const { return steps_; }
    uint32_t sample_count() const { return samples_; }
    uint32_t reject_count() const { return rejects_; }

    void reset()
    {
        *this = TimeSyncClient{};
    }

private:
    // |a-b| по int32 с wraparound.
    static int32_t diff(int32_t a, int32_t b)
    {
        const int32_t d = a - b;
        return d < 0 ? -d : d;
    }

    int32_t offset_ms_ = 0;
    uint32_t last_sample_ms_ = 0;
    uint32_t pending_t1_ = 0;
    bool pending_ = false;
    bool synced_ = false;
    uint32_t steps_ = 0;
    uint32_t samples_ = 0;
    uint32_t rejects_ = 0;
};

}  // namespace blimp::net
