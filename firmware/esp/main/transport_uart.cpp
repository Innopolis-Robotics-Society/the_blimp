// blimpnet: транспорт UART к FC (см. transport_uart.hpp).

#include "transport_uart.hpp"

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace blimp::node {

namespace {

constexpr const char *kTag = "uart";
constexpr uart_port_t kUartPort = UART_NUM_1;
constexpr size_t kRxChunk = 256;
constexpr size_t kRxBufSize = 2048;
constexpr size_t kTxBufSize = 2048;

}  // namespace

bool UartTransport::init(int tx_pin, int rx_pin, int baud, RxHandler on_bytes,
                         void *ctx)
{
    on_bytes_ = on_bytes;
    ctx_ = ctx;

    uart_config_t cfg = {};
    cfg.baud_rate = baud;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    if (uart_driver_install(kUartPort, kRxBufSize, kTxBufSize, 0, nullptr, 0) !=
        ESP_OK) {
        ESP_LOGE(kTag, "uart_driver_install failed");
        return false;
    }
    if (uart_param_config(kUartPort, &cfg) != ESP_OK ||
        uart_set_pin(kUartPort, tx_pin, rx_pin, UART_PIN_NO_CHANGE,
                     UART_PIN_NO_CHANGE) != ESP_OK) {
        ESP_LOGE(kTag, "uart config failed (tx=%d rx=%d baud=%d)", tx_pin,
                 rx_pin, baud);
        uart_driver_delete(kUartPort);
        return false;
    }

    if (xTaskCreate(&UartTransport::reader_task, "blimp_uart_rx", 4096, this, 10,
                    nullptr) != pdPASS) {
        ESP_LOGE(kTag, "reader task create failed");
        uart_driver_delete(kUartPort);
        return false;
    }

    ESP_LOGI(kTag, "up: tx=%d rx=%d baud=%d", tx_pin, rx_pin, baud);
    return true;
}

bool UartTransport::transmit(const uint8_t *frame, size_t len)
{
    if (frame == nullptr || len == 0) {
        ++stats_.tx_fail;
        return false;
    }
    const int written =
        uart_write_bytes(kUartPort, frame, static_cast<size_t>(len));
    if (written != static_cast<int>(len)) {
        ++stats_.tx_fail;
        return false;
    }
    stats_.tx_bytes += len;
    return true;
}

void UartTransport::reader_task(void *arg)
{
    UartTransport *self = static_cast<UartTransport *>(arg);
    uint8_t buf[kRxChunk];
    for (;;) {
        const int n = uart_read_bytes(kUartPort, buf, sizeof buf,
                                      pdMS_TO_TICKS(100));
        if (n > 0) {
            self->stats_.rx_bytes += static_cast<uint32_t>(n);
            if (self->on_bytes_ != nullptr) {
                self->on_bytes_(self->ctx_, buf, static_cast<size_t>(n));
            }
        }
    }
}

}  // namespace blimp::node
