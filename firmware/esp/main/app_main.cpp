// ESP-узел blimpnet (трек C3): роутер flood+TTL поверх ESP-NOW и UART,
// HELLO-маяк, авто-PONG, консоль. Ядро протокола — общий src/core/net
// (docs/p2p-network.md).
//
// Потоки: app_main — суперцикл узла (tick роутера/маяка, 50 мс);
// WiFi-задача — приём ESP-NOW (on_frame); задача UART — приём байтов
// (on_bytes); задача консоли — CLI.

#include <cstdio>

#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "core/net/net.hpp"

#include "channel_mgr.hpp"
#include "console.hpp"
#include "led_status.hpp"
#include "ota.hpp"
#include "rpc.hpp"
#include "util_time.hpp"
#include "node_config.hpp"
#include "transport_espnow.hpp"
#include "transport_uart.hpp"

namespace {

using namespace blimp::net;
using blimp::node::AppContext;
using blimp::node::ChannelMgrConfig;
using blimp::node::EspNowTransport;
using blimp::node::LedState;
using blimp::node::NodeConfig;
using blimp::node::Role;
using blimp::node::UartTransport;
using blimp::node::channel_mgr_init;
using blimp::node::channel_mgr_on_switch;
using blimp::node::channel_mgr_tick;
using blimp::node::now_ms;
using blimp::node::ota_on_message;
using blimp::node::ota_on_message;
using blimp::node::rpc_on_request;
using blimp::node::rpc_on_response;

constexpr const char *kTag = "blimp";
constexpr uint32_t kTickPeriodMs = 50;

// ---- Доставка приложению (вызывается из роутера) ----

void on_deliver(void *ctx, const Message &msg)
{
    NodeApp *node_app = static_cast<NodeApp *>(ctx);

    // Сервисные сообщения потребляет NodeApp (PING -> PONG, CHANNEL_SWITCH).
    if (node_app->on_message(msg)) {
        return;
    }

    // RPC: удалённое управление узлом (запрос — выполнить, ответ — клиенту).
    if (msg.type == kMsgRpcRequest) {
        rpc_on_request(msg);
        return;
    }
    if (msg.type == kMsgRpcResponse) {
        rpc_on_response(msg);
        return;
    }

    // OTA: приём образа (FILE_START/FILE_CHUNK/FILE_END).
    if (msg.type == kMsgFileStart || msg.type == kMsgFileChunk ||
        msg.type == kMsgFileEnd) {
        ota_on_message(msg);
        return;
    }

    // PONG — редкий и важный (round-trip/RTT): печатается ДО анти-флуда —
    // иначе в потоке телеметрии бюджет строк/с съедается и pong не виден
    // (кадры телеметрии FC приходят десятками в секунду).
    if (msg.type == kMsgPong && msg.len == 4) {
        static uint32_t pong_seen = 0;  // счётчик принятых PONG (диагностика)
        ++pong_seen;
        uint32_t ts = 0;
        for (size_t i = 0; i < 4; ++i) {
            ts |= static_cast<uint32_t>(msg.data[i]) << (8 * i);
        }
        std::printf("pong ← 0x%04X, rtt %lu мс (#%lu)\n", msg.src,
                    static_cast<unsigned long>(now_ms() - ts),
                    static_cast<unsigned long>(pong_seen));
        return;
    }

    // Анти-флуд: не больше 20 строк/с — printf из WiFi/UART-задач при
    // потоке сообщений вязнет в TX консоли и душит радио-задачу.
    static uint32_t window_start = 0;
    static uint8_t printed = 0;
    const uint32_t t = now_ms();
    if (t - window_start >= 1000) {
        window_start = t;
        printed = 0;
    }
    if (printed >= 20) {
        return;
    }
    ++printed;

    std::printf("rx: type=0x%02X src=0x%04X len=%u%s\n", msg.type, msg.src,
                static_cast<unsigned>(msg.len),
                msg.was_fragmented ? " (frag)" : "");
}

// ---- Приём из транспортов (кадры/байты -> роутер) ----

void on_espnow_frame(void *ctx, const uint8_t *frame, size_t len)
{
    Router *router = static_cast<Router *>(ctx);
    router->on_frame(frame, len);
}

void on_uart_bytes(void *ctx, const uint8_t *bytes, size_t len)
{
    Router *router = static_cast<Router *>(ctx);
    router->on_bytes(bytes, len);
}

// ---- Светодиод состояния: см. led_status.hpp (fault/alone/linked) ----

}  // namespace

extern "C" void app_main(void)
{
    // Консоль (UART0) — через драйвер UART: регистровый VFS-драйвер при
    // переполнении вывода КРУТИТСЯ в busy-poll (uart_tx_char ждёт FIFO
    // без yield) — task watchdog ронял узел при потоке данных по COM.
    // Драйвер буферизует TX и ждёт с yield.
    if (uart_driver_install(UART_NUM_0, 4096, 8192, 0, nullptr, 0) == ESP_OK) {
        uart_vfs_dev_use_driver(0);
    } else {
        ESP_LOGW(kTag, "uart0 driver: не удалось установить");
    }

    // NVS — конфиг узла (первый запуск: пусто, остаются дефолты Kconfig).
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(kTag, "nvs: erase + reinit");
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "nvs_flash_init: %s", esp_err_to_name(err));
    }

    static NodeConfig cfg;
    blimp::node::config_load(cfg);
    ESP_LOGI(kTag, "node 0x%04X role=%s channel=%u", cfg.node_id,
             cfg.role == Role::Air ? "air" : "ground", cfg.channel);

    blimp::node::led_init();

    // Ядро blimpnet создаётся ДО транспортов: колбэки приёма ведут в роутер.
    static Fanout fanout;
    static NetConfig net_cfg;
    net_cfg.node_id = cfg.node_id;
    net_cfg.neighbor_timeout_ms = CONFIG_BLIMP_NEIGHBOR_TIMEOUT_MS;
    // Случайный стартовый seq: после ребута кадры не должны совпадать со
    // старыми (src, seq) в дедуп-кеше соседей (см. net_router.hpp).
    net_cfg.seq_start = static_cast<uint16_t>(esp_random());
    static Router router(net_cfg, fanout);

    static NodeApp::Config app_cfg;
    app_cfg.role = static_cast<uint8_t>(cfg.role);
    app_cfg.app_ver = CONFIG_BLIMP_FW_VER;
    app_cfg.hello_period_ms = CONFIG_BLIMP_HELLO_PERIOD_MS;
    static NodeApp node_app(router, app_cfg);

    router.set_deliver(&on_deliver, &node_app);

    // Транспорт ESP-NOW — всегда; UART к FC — по конфигу.
    static EspNowTransport espnow;
    const bool espnow_ok = espnow.init(cfg.channel, &on_espnow_frame, &router);
    if (!espnow_ok) {
        ESP_LOGE(kTag, "ESP-NOW init failed — узел глухой, чинить!");
        // Не выходим: консоль для диагностики всё равно нужна.
    }
    fanout.add(&espnow);

    static UartTransport uart;
    if (cfg.uart_enabled) {
        if (uart.init(cfg.uart_tx_pin, cfg.uart_rx_pin, cfg.uart_baud,
                      &on_uart_bytes, &router)) {
            fanout.add(&uart);
        } else {
            ESP_LOGE(kTag, "UART init failed — работаем только на ESP-NOW");
        }
    }

    // Менеджер канала: сеть сама выбирает тихий канал и переключается
    // целиком; одиночка ищет сеть. Координатор — узел с ролью ground.
    static ChannelMgrConfig ch_cfg;
    ch_cfg.auto_enabled = cfg.chan_auto;
    ch_cfg.coordinator = cfg.role == Role::Ground;
    ch_cfg.home_channel = cfg.channel;
    channel_mgr_init(ch_cfg, &espnow, &router, &cfg);
    node_app.set_channel_switch(&channel_mgr_on_switch, nullptr);

    static AppContext ctx;
    ctx.router = &router;
    ctx.node_app = &node_app;
    ctx.cfg = &cfg;
    ctx.espnow = &espnow;
    ctx.uart = cfg.uart_enabled ? &uart : nullptr;
    blimp::node::rpc_init(&ctx);
    blimp::node::ota_init(&router);
    blimp::node::console_start(&ctx);

    ESP_LOGI(kTag, "node up (fw %d, hello %d ms)", CONFIG_BLIMP_FW_VER,
             CONFIG_BLIMP_HELLO_PERIOD_MS);

    // Суперцикл узла.
    for (;;) {
        const uint32_t t = now_ms();
        router.tick(t);
        node_app.tick(t);  // HELLO-маяк по расписанию
        channel_mgr_tick(t);  // сканы эфира, поиск сети, переключения

        // Светодиод состояния: linked — когда есть соседи (таблица HELLO).
        if (!espnow_ok) {
            blimp::node::led_set_state(LedState::Fault);
        } else {
            blimp::node::led_set_state(router.neighbor_count() > 0
                                           ? LedState::Linked
                                           : LedState::Alone);
        }
        blimp::node::led_tick(t);

        vTaskDelay(pdMS_TO_TICKS(kTickPeriodMs));
    }
}
