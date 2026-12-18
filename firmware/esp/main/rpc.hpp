#pragma once

// Удалённое управление узлом через blimpnet (RPC): запрос — команда консоли
// узла, ответ — её текст (типы 0x06/0x07, см. core/net/net_node.hpp).
// Полный контроль любого узла сети через соседа-шлюз: `ask <id> <команда>`.
//
// Сервер: запрос из сети выполняется в отдельной задаче (не в WiFi/радио-
// задаче и не в суперцикле) — команда не должна душить радио.
// Клиент: rpc_ask ждёт ответ (need_ack-ретрансмиссии покрывают потери).

#include <cstddef>
#include <cstdint>

#include "core/net/net_router.hpp"

#include "console.hpp"

namespace blimp::node {

void rpc_init(AppContext *ctx);

// Запрос из сети (из deliver-колбэка): запоминается, выполняется в rpc-задаче.
void rpc_on_request(const blimp::net::Message &msg);

// Ответ из сети (клиентская часть, из deliver-колбэка).
void rpc_on_response(const blimp::net::Message &msg);

// Клиент: выполнить команду cmd на узле dst. Текст ответа — в out
// (NUL-терминирован). false — нет ответа за timeout_ms.
bool rpc_ask(blimp::net::Router &router, uint16_t dst, const char *cmd,
             char *out, size_t cap, uint32_t timeout_ms);

}  // namespace blimp::node
