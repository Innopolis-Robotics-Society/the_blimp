#pragma once

// Консоль/CLI ESP-узла blimpnet: статус, диагностика, ping, provision
// (node id / роль / канал → NVS). Работает на stdin/stdout (VFS-консоль).

#include "core/net/net_node.hpp"
#include "core/net/net_router.hpp"

#include "node_config.hpp"
#include "transport_espnow.hpp"
#include "transport_uart.hpp"

namespace blimp::node {

struct AppContext {
    blimp::net::Router *router = nullptr;
    blimp::net::NodeApp *node_app = nullptr;
    NodeConfig *cfg = nullptr;
    EspNowTransport *espnow = nullptr;
    UartTransport *uart = nullptr;
    bool bridge_requested = false;  // команда bridge: сырой поток UART0<->эфир
};

// Запуск задачи консоли (чтение команд с stdin).
void console_start(AppContext *ctx);

// Выполнить команду консоли с захватом вывода (RPC-сервер). Возвращает
// длину текста ответа (NUL-терминирован в out_buf).
size_t console_exec(AppContext *ctx, const char *cmd, char *out_buf, size_t cap);

}  // namespace blimp::node
