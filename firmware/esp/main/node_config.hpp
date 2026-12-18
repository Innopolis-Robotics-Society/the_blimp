#pragma once

// Конфигурация ESP-узла blimpnet: NVS (namespace "blimp") + дефолты Kconfig.
// NVS-ключи: node_id u16, role u8, channel u8, uart_en u8, uart_tx i32,
// uart_rx i32, uart_baud u32. Отсутствующие ключи — дефолт из Kconfig.

#include <cstdint>

#include "sdkconfig.h"

namespace blimp::node {

enum class Role : uint8_t {
    Ground = 0,  // база / земля
    Air = 1,     // борт
};

#ifdef CONFIG_BLIMP_UART_ENABLE
constexpr bool kUartEnabledDefault = true;
#else
constexpr bool kUartEnabledDefault = false;
#endif

#ifdef CONFIG_BLIMP_CHANNEL_AUTO
constexpr bool kChanAutoDefault = true;
#else
constexpr bool kChanAutoDefault = false;
#endif

struct NodeConfig {
    uint16_t node_id = CONFIG_BLIMP_DEFAULT_NODE_ID;
    Role role = static_cast<Role>(CONFIG_BLIMP_DEFAULT_ROLE);
    uint8_t channel = CONFIG_BLIMP_ESPNOW_CHANNEL;
    bool chan_auto = kChanAutoDefault;  // авто-выбор тихого канала
    bool uart_enabled = kUartEnabledDefault;
    int uart_tx_pin = CONFIG_BLIMP_UART_TX_PIN;
    int uart_rx_pin = CONFIG_BLIMP_UART_RX_PIN;
    int uart_baud = CONFIG_BLIMP_UART_BAUD;
};

// Загрузка конфига: NVS поверх дефолтов Kconfig. Ошибки NVS не фатальны —
// остаются дефолты (первый запуск до provision).
void config_load(NodeConfig &cfg);

// Сохранение конфига в NVS. false — ошибка записи.
bool config_save(const NodeConfig &cfg);

}  // namespace blimp::node
