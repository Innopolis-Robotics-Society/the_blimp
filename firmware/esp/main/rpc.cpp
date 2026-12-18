// Удалённое управление узлом через blimpnet (см. rpc.hpp).

#include "rpc.hpp"

#include <cstring>

#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "core/net/net_node.hpp"
#include "task_queue.hpp"
#include "util_time.hpp"

namespace blimp::node {

namespace {

constexpr const char *kTag = "rpc";
constexpr size_t kCmdMax = 128;
constexpr size_t kRespTextMax =
    blimp::net::kMaxMessageLen - blimp::net::kRpcRespHeaderLen;

using blimp::net::kMsgRpcRequest;
using blimp::net::kMsgRpcResponse;
using blimp::net::kSeqInvalid;
using blimp::net::make_rpc_request;
using blimp::net::make_rpc_response;
using blimp::net::parse_rpc_request;
using blimp::net::parse_rpc_response;

AppContext *g_ctx = nullptr;

// Сервер: очередь отложенных запросов (SPSC: WiFi-задача кладёт, rpc-задача
// берёт). Параллельные команды разным узлам не затирают друг друга.
struct Pending {
    uint16_t src = 0;
    uint8_t req_id = 0;
    char cmd[kCmdMax] = {};
};
TaskQueue<Pending, 4> g_queue;
uint32_t g_q_dropped = 0;  // очередь полна — запрос потерян (исток повторит)

// Клиент: слот ответа ОДИН, но исходящие RPC сериализованы exec_lock
// (rpc_ask вызывается только из команд консоли — они всегда под exec_lock),
// поэтому параллельные запросы одного узла невозможны.
struct Answer {
    bool ready = false;
    uint8_t req_id = 0;
    uint8_t status = 0;
    size_t len = 0;
    char text[blimp::net::kMaxMessageLen] = {};
};
Answer g_answer;
portMUX_TYPE g_answer_mux = portMUX_INITIALIZER_UNLOCKED;
uint8_t g_next_req_id = 0;

// Серверная задача: выполняет команду консоли и шлёт ответ (send_long —
// длинный ответ фрагментируется). «reboot» — ответ ДО перезагрузки.
void rpc_task(void *)
{
    for (;;) {
        Pending p;
        if (!g_queue.pop(p)) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        uint8_t payload[blimp::net::kMaxMessageLen];
        size_t n = 0;
        bool do_reboot = false;
        if (std::strcmp(p.cmd, "reboot") == 0) {
            static const char kReboot[] = "reboot...\n";
            n = make_rpc_response(payload, sizeof payload, p.req_id, 0,
                                  reinterpret_cast<const uint8_t *>(kReboot),
                                  sizeof kReboot - 1);
            do_reboot = true;
        } else {
            static char text[kRespTextMax + 1];
            const size_t len = console_exec(g_ctx, p.cmd, text, sizeof text);
            n = make_rpc_response(payload, sizeof payload, p.req_id, 0,
                                  reinterpret_cast<const uint8_t *>(text), len);
        }
        if (n > 0 && g_ctx != nullptr && g_ctx->router != nullptr) {
            g_ctx->router->send_long(p.src, kMsgRpcResponse, payload, n, true);
        }
        if (do_reboot) {
            vTaskDelay(pdMS_TO_TICKS(500));  // дать ответу уйти
            esp_restart();
        }
    }
}

}  // namespace

void rpc_init(AppContext *ctx)
{
    g_ctx = ctx;
    xTaskCreate(&rpc_task, "blimp_rpc", 4096, nullptr, 3, nullptr);
    ESP_LOGI(kTag, "up: удалённая консоль включена");
}

void rpc_on_request(const blimp::net::Message &msg)
{
    uint8_t req_id = 0;
    const uint8_t *cmd = nullptr;
    size_t cmd_len = 0;
    if (!parse_rpc_request(msg.data, msg.len, req_id, cmd, cmd_len) ||
        cmd_len == 0 || cmd_len >= kCmdMax) {
        return;
    }
    char cmd_copy[kCmdMax];
    std::memcpy(cmd_copy, cmd, cmd_len);
    cmd_copy[cmd_len] = '\0';

    Pending slot;
    slot.src = msg.src;
    slot.req_id = req_id;
    std::memcpy(slot.cmd, cmd_copy, cmd_len + 1);
    if (!g_queue.push(slot)) {
        ++g_q_dropped;  // очередь полна — теряем (исток повторит, он с need_ack)
    }
    ESP_LOGI(kTag, "запрос от 0x%04X: %s", msg.src, cmd_copy);
}

void rpc_on_response(const blimp::net::Message &msg)
{
    uint8_t req_id = 0;
    uint8_t status = 0;
    const uint8_t *text = nullptr;
    size_t text_len = 0;
    if (!parse_rpc_response(msg.data, msg.len, req_id, status, text, text_len) ||
        text_len >= sizeof g_answer.text) {
        return;
    }
    portENTER_CRITICAL(&g_answer_mux);
    g_answer.ready = true;
    g_answer.req_id = req_id;
    g_answer.status = status;
    g_answer.len = text_len;
    std::memcpy(g_answer.text, text, text_len);
    g_answer.text[text_len] = '\0';
    portEXIT_CRITICAL(&g_answer_mux);
}

bool rpc_ask(blimp::net::Router &router, uint16_t dst, const char *cmd,
             char *out, size_t cap, uint32_t timeout_ms)
{
    if (cmd == nullptr || out == nullptr || cap == 0) {
        return false;
    }

    uint8_t payload[blimp::net::kMaxPayload];
    portENTER_CRITICAL(&g_answer_mux);
    const uint8_t req_id = ++g_next_req_id;
    g_answer.ready = false;
    g_answer.req_id = req_id;
    portEXIT_CRITICAL(&g_answer_mux);

    const size_t cmd_len = std::strlen(cmd);
    const size_t n = make_rpc_request(payload, sizeof payload, req_id, cmd,
                                      cmd_len);
    if (n == 0 ||
        router.send(dst, kMsgRpcRequest, payload, n, true) == kSeqInvalid) {
        return false;
    }

    const uint32_t start = now_ms();
    while (now_ms() - start < timeout_ms) {
        portENTER_CRITICAL(&g_answer_mux);
        const bool got = g_answer.ready && g_answer.req_id == req_id;
        if (got) {
            const size_t copy =
                g_answer.len < cap - 1 ? g_answer.len : cap - 1;
            std::memcpy(out, g_answer.text, copy);
            out[copy] = '\0';
            g_answer.ready = false;
        }
        portEXIT_CRITICAL(&g_answer_mux);
        if (got) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return false;
}

}  // namespace blimp::node
