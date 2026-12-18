// Конфигурация ESP-узла: NVS поверх дефолтов Kconfig (см. node_config.hpp).

#include "node_config.hpp"

#include <cstdio>

#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

namespace blimp::node {

namespace {

constexpr const char *kNvsNamespace = "blimp";

// Открывает namespace для чтения/записи; false — NVS не готов.
bool open_nvs(nvs_handle_t *out, bool read_write)
{
    esp_err_t err = nvs_open(kNvsNamespace,
                             read_write ? NVS_READWRITE : NVS_READONLY, out);
    return err == ESP_OK;
}

}  // namespace

void config_load(NodeConfig &cfg)
{
    nvs_handle_t h;
    if (!open_nvs(&h, false)) {
        std::printf("blimp: NVS пуст/недоступен — дефолты Kconfig\n");
        return;
    }

    uint16_t node_id = cfg.node_id;
    if (nvs_get_u16(h, "node_id", &node_id) == ESP_OK) {
        cfg.node_id = node_id;
    }
    uint8_t u8 = 0;
    if (nvs_get_u8(h, "role", &u8) == ESP_OK && u8 <= 1) {
        cfg.role = static_cast<Role>(u8);
    }
    if (nvs_get_u8(h, "channel", &u8) == ESP_OK && u8 >= 1 && u8 <= 13) {
        cfg.channel = u8;
    }
    if (nvs_get_u8(h, "chan_auto", &u8) == ESP_OK) {
        cfg.chan_auto = u8 != 0;
    }
    if (nvs_get_u8(h, "uart_en", &u8) == ESP_OK) {
        cfg.uart_enabled = u8 != 0;
    }
    int32_t i32 = 0;
    if (nvs_get_i32(h, "uart_tx", &i32) == ESP_OK) {
        cfg.uart_tx_pin = i32;
    }
    if (nvs_get_i32(h, "uart_rx", &i32) == ESP_OK) {
        cfg.uart_rx_pin = i32;
    }
    if (nvs_get_i32(h, "uart_baud", &i32) == ESP_OK && i32 > 0) {
        cfg.uart_baud = i32;
    }
    nvs_close(h);
}

bool config_save(const NodeConfig &cfg)
{
    nvs_handle_t h;
    if (!open_nvs(&h, true)) {
        return false;
    }
    bool ok = true;
    ok = ok && nvs_set_u16(h, "node_id", cfg.node_id) == ESP_OK;
    ok = ok && nvs_set_u8(h, "role", static_cast<uint8_t>(cfg.role)) == ESP_OK;
    ok = ok && nvs_set_u8(h, "channel", cfg.channel) == ESP_OK;
    ok = ok && nvs_set_u8(h, "chan_auto", cfg.chan_auto ? 1 : 0) == ESP_OK;
    ok = ok && nvs_set_u8(h, "uart_en", cfg.uart_enabled ? 1 : 0) == ESP_OK;
    ok = ok && nvs_set_i32(h, "uart_tx", cfg.uart_tx_pin) == ESP_OK;
    ok = ok && nvs_set_i32(h, "uart_rx", cfg.uart_rx_pin) == ESP_OK;
    ok = ok && nvs_set_i32(h, "uart_baud", cfg.uart_baud) == ESP_OK;
    ok = ok && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

}  // namespace blimp::node
