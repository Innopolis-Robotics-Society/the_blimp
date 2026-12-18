// blimpnet: транспорт ESP-NOW (см. transport_espnow.hpp).

#include "transport_espnow.hpp"

#include <cstring>

#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "sdkconfig.h"

namespace blimp::node {

namespace {

constexpr const char *kTag = "espnow";

// Broadcast-адрес для flood-рассылки.
constexpr uint8_t kBroadcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// Лимит payload одного ESP-NOW-пакета: v1 — 250, v2 — 1470 (агрегация
// vendor-элементов). Версия — свойство прошивки Wi-Fi, узнаём в init().
constexpr size_t kMaxPayloadV1 = ESP_NOW_MAX_DATA_LEN;
constexpr size_t kMaxPayloadV2 = ESP_NOW_MAX_DATA_LEN_V2;

}  // namespace

EspNowTransport *EspNowTransport::instance_ = nullptr;

bool EspNowTransport::init(uint8_t channel, RxHandler on_frame, void *ctx)
{
    if (instance_ != nullptr) {
        return false;  // одиночка (один радио-интерфейс)
    }
    on_frame_ = on_frame;
    ctx_ = ctx;

    // Wi-Fi STA без IP — только радио для ESP-NOW.
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(kTag, "esp_netif_init: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(kTag, "esp_event_loop: %s", esp_err_to_name(err));
        return false;
    }

    wifi_init_config_t wifi_cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&wifi_cfg) != ESP_OK) {
        ESP_LOGE(kTag, "esp_wifi_init failed");
        return false;
    }
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_mode(WIFI_MODE_STA);
    if (esp_wifi_start() != ESP_OK) {
        ESP_LOGE(kTag, "esp_wifi_start failed");
        return false;
    }
    if (esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
        ESP_LOGE(kTag, "set channel %u failed", channel);
        return false;
    }

    if (esp_now_init() != ESP_OK) {
        ESP_LOGE(kTag, "esp_now_init failed");
        return false;
    }
    esp_now_register_send_cb(&EspNowTransport::send_cb);
    esp_now_register_recv_cb(&EspNowTransport::recv_cb);

    esp_now_peer_info_t peer = {};
    std::memcpy(peer.peer_addr, kBroadcastMac, sizeof kBroadcastMac);
    peer.channel = 0;  // 0 — «текущий канал»: пир следует за set_channel()
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    if (!esp_now_is_peer_exist(kBroadcastMac) &&
        esp_now_add_peer(&peer) != ESP_OK) {
        ESP_LOGE(kTag, "add broadcast peer failed");
        return false;
    }

    // Версия ESP-NOW (v2 — кадры до 1470 Б одним пакетом; blimpnet-кадр
    // максимум 253 Б — проходит и в v1 только при len <= 250).
    uint32_t version = 1;
    esp_now_get_version(&version);
    max_frame_len_ = version >= 2 ? kMaxPayloadV2 : kMaxPayloadV1;

    instance_ = this;
    channel_ = channel;
    ESP_LOGI(kTag, "up: channel %u, espnow v%lu, max payload %u B", channel,
             static_cast<unsigned long>(version),
             static_cast<unsigned>(max_frame_len_));
    return true;
}

bool EspNowTransport::transmit(const uint8_t *frame, size_t len)
{
    if (frame == nullptr || len == 0 || len > max_frame_len_) {
        ++stats_.tx_fail;
        return false;
    }
    if (esp_now_send(kBroadcastMac, frame, len) != ESP_OK) {
        ++stats_.tx_fail;
        return false;
    }
    ++stats_.tx_ok;
    return true;
}

bool EspNowTransport::set_channel(uint8_t channel)
{
    if (channel < 1 || channel > 13) {
        return false;
    }
    if (esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
        ESP_LOGE(kTag, "set channel %u failed", channel);
        return false;
    }
    channel_ = channel;
    return true;
}

void EspNowTransport::set_bridge(RxHandler hook, void *ctx)
{
    bridge_hook_ = hook;
    bridge_ctx_ = ctx;
}

void EspNowTransport::send_cb(const esp_now_send_info_t *tx_info,
                              esp_now_send_status_t status)
{
    (void)tx_info;
    (void)status;  // MAC-подтверждение доставки не гарантирует — есть blimpnet ACK
}

void EspNowTransport::recv_cb(const esp_now_recv_info_t *info,
                              const uint8_t *data, int data_len)
{
    (void)info;
    if (instance_ == nullptr || data == nullptr || data_len <= 0) {
        return;
    }
    ++instance_->stats_.rx_frames;
    if (instance_->bridge_hook_ != nullptr) {
        instance_->bridge_hook_(instance_->bridge_ctx_, data,
                                static_cast<size_t>(data_len));
        return;
    }
    if (instance_->on_frame_ != nullptr) {
        instance_->on_frame_(instance_->ctx_, data,
                             static_cast<size_t>(data_len));
    }
}

}  // namespace blimp::node
