#pragma once

// blimpnet: транспорт ESP-NOW — кадр протокола = payload одного ESP-NOW-пакета.
// Отправка — broadcast (ff:ff:ff:ff:ff:ff): flood «всем соседям» по эфиру.
// Приём — колбэк из WiFi-задачи: кадр валидируется ядром (Router::on_frame).

#include <cstddef>
#include <cstdint>

#include "esp_now.h"
#include "core/net/net_transport.hpp"

namespace blimp::node {

class EspNowTransport : public blimp::net::Transport {
public:
    // Колбэк принятого кадра (вызывается из WiFi-задачи; буфер валиден
    // только на время вызова).
    using RxHandler = void (*)(void *ctx, const uint8_t *frame, size_t len);

    // Инициализация Wi-Fi STA + ESP-NOW на канале; false — ошибка.
    bool init(uint8_t channel, RxHandler on_frame, void *ctx);

    // Кадр в эфир (blimpnet::Transport). false — кадр длиннее лимита ESP-NOW
    // или esp_now_send() отклонил.
    bool transmit(const uint8_t *frame, size_t len) override;

    // Смена Wi-Fi канала (ESP-NOW следует за ним). false — ошибка.
    bool set_channel(uint8_t channel);

    // Мост «сырой эфир» (консольная команда bridge): пока хук установлен,
    // сырые байты эфира идут ему вместо роутера — PC-сторона работает с
    // эфиром напрямую (прошивка узлов по воздуху, OTA).
    void set_bridge(RxHandler hook, void *ctx);

    // Текущий Wi-Fi канал.
    uint8_t channel() const { return channel_; }

    struct Stats {
        uint32_t tx_ok = 0;     // принято ESP-NOW к отправке
        uint32_t tx_fail = 0;   // esp_now_send() отклонил / лимит длины
        uint32_t rx_frames = 0; // принято кадров из эфира
    };

    Stats stats() const { return stats_; }

private:
    static void send_cb(const esp_now_send_info_t *tx_info,
                        esp_now_send_status_t status);
    static void recv_cb(const esp_now_recv_info_t *info, const uint8_t *data,
                        int data_len);

    static EspNowTransport *instance_;

    RxHandler on_frame_ = nullptr;
    void *ctx_ = nullptr;
    RxHandler bridge_hook_ = nullptr;
    void *bridge_ctx_ = nullptr;
    size_t max_frame_len_ = ESP_NOW_MAX_DATA_LEN;  // v1: 250, v2: 1470
    uint8_t channel_ = 0;
    Stats stats_;
};

}  // namespace blimp::node
