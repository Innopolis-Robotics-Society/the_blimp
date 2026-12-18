// Минимальный драйвер WS2812-RGB (см. led_ws2812.hpp).
// Тайминги @ 10 МГц (0.1 мкс/тик): bit0 = 0.3 мкс high + 0.9 мкс low,
// bit1 = 0.9 мкс high + 0.3 мкс low; reset — пауза > 50 мкс после кадра
// (между нашими записями — миллисекунды, хватает).

#include "led_ws2812.hpp"

#include "driver/rmt_tx.h"
#include "esp_log.h"

namespace blimp::node {

namespace {

constexpr const char *kTag = "ws2812";
constexpr uint32_t kResolutionHz = 10 * 1000 * 1000;  // 0.1 мкс/тик

rmt_channel_handle_t g_tx_chan = nullptr;
rmt_encoder_handle_t g_encoder = nullptr;

}  // namespace

bool ws2812_init(int gpio)
{
    if (g_tx_chan != nullptr) {
        return true;
    }

    rmt_tx_channel_config_t chan_cfg = {};
    chan_cfg.gpio_num = static_cast<gpio_num_t>(gpio);
    chan_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    chan_cfg.resolution_hz = kResolutionHz;
    chan_cfg.mem_block_symbols = 48;
    chan_cfg.trans_queue_depth = 4;
    if (rmt_new_tx_channel(&chan_cfg, &g_tx_chan) != ESP_OK) {
        ESP_LOGE(kTag, "rmt channel failed (gpio %d)", gpio);
        return false;
    }

    rmt_bytes_encoder_config_t enc_cfg = {};
    enc_cfg.bit0.level0 = 1;
    enc_cfg.bit0.duration0 = 3;  // 0.3 мкс
    enc_cfg.bit0.level1 = 0;
    enc_cfg.bit0.duration1 = 9;  // 0.9 мкс
    enc_cfg.bit1.level0 = 1;
    enc_cfg.bit1.duration0 = 9;  // 0.9 мкс
    enc_cfg.bit1.level1 = 0;
    enc_cfg.bit1.duration1 = 3;  // 0.3 мкс
    enc_cfg.flags.msb_first = 1;
    if (rmt_new_bytes_encoder(&enc_cfg, &g_encoder) != ESP_OK) {
        ESP_LOGE(kTag, "bytes encoder failed");
        rmt_del_channel(g_tx_chan);
        g_tx_chan = nullptr;
        return false;
    }
    if (rmt_enable(g_tx_chan) != ESP_OK) {
        ESP_LOGE(kTag, "rmt enable failed");
        return false;
    }

    ESP_LOGI(kTag, "up: gpio %d", gpio);
    return true;
}

void ws2812_write(uint8_t r, uint8_t g, uint8_t b)
{
    if (g_tx_chan == nullptr || g_encoder == nullptr) {
        return;
    }
    const uint8_t grb[3] = {g, r, b};  // WS2812: порядок G, R, B
    rmt_transmit_config_t tx_cfg = {};
    tx_cfg.loop_count = 0;
    if (rmt_transmit(g_tx_chan, g_encoder, grb, sizeof grb, &tx_cfg) == ESP_OK) {
        rmt_tx_wait_all_done(g_tx_chan, 100);
    }
}

bool ws2812_ready()
{
    return g_tx_chan != nullptr;
}

}  // namespace blimp::node
