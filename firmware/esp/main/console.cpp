// Консоль/CLI ESP-узла blimpnet (см. console.hpp).
// Команды: help, info, stats, neighbors, ping <id>, echo <id> <text>,
// tx <id> <type> [<hex>], id <n>, role <air|ground>, chan <n>,
// uart [<baud> [tx rx]], save, reboot.

#include "channel_mgr.hpp"
#include "console.hpp"

#include "rpc.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <fcntl.h>
#include <unistd.h>

#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "led_status.hpp"
#include "util_time.hpp"

namespace blimp::node {

namespace {

using blimp::net::kMsgEcho;
using blimp::net::kMsgPing;
using blimp::net::Neighbor;

// Строка похожа на текстовую команду (не бинарный мусор от чужих
// протоколов — MAVLink и т.п. из инструментов вроде дашборда). Мусор
// молча отбрасывается: его эхо забивало консоль и роняло узел.
bool is_text_line(const char *s)
{
    size_t total = 0;
    size_t printable = 0;
    for (const char *p = s; *p != '\0'; ++p) {
        ++total;
        const unsigned char c = static_cast<unsigned char>(*p);
        if (c == '\t' || (c >= 0x20 && c < 0x7F)) {
            ++printable;
        }
    }
    return total == 0 || printable * 2 >= total;
}

// ---- Вывод команд: в консоль или в буфер захвата (RPC) ----

char *g_out_buf = nullptr;  // != nullptr — идёт console_exec (RPC)
size_t g_out_len = 0;
size_t g_out_cap = 0;
SemaphoreHandle_t g_exec_lock = nullptr;  // сериализация выполнения команд

void out(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

void out(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    if (g_out_buf != nullptr) {
        if (g_out_len + 1 < g_out_cap) {
            const size_t avail = g_out_cap - g_out_len;
            const int n = std::vsnprintf(g_out_buf + g_out_len, avail, fmt, ap);
            if (n > 0) {
                g_out_len += static_cast<size_t>(n) < avail
                                 ? static_cast<size_t>(n)
                                 : avail - 1;
            }
        }
    } else {
        std::vprintf(fmt, ap);
    }
    va_end(ap);
}

void exec_lock()
{
    if (g_exec_lock == nullptr) {
        g_exec_lock = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(g_exec_lock, portMAX_DELAY);
}

void exec_unlock()
{
    xSemaphoreGive(g_exec_lock);
}

void print_help()
{
    out(
        "Команды:\n"
        "  help                    — эта справка\n"
        "  info                    — узел: id, роль, канал, аптайм\n"
        "  stats                   — счётчики blimpnet и транспортов\n"
        "  neighbors               — соседи (из HELLO)\n"
        "  ping <id>               — PING узлу (id dec или 0x hex)\n"
        "  echo <id> <text>        — ECHO узлу (прикладной)\n"
        "  tx <id> <type> [<hex>]  — сырой blimpnet-кадр (отладка/инъекция)\n"
        "  id <n>                  — node id (в RAM; save для NVS)\n"
        "  role <air|ground>       — роль (в RAM; save для NVS)\n"
        "  chan [<1..13>|auto <on|off>|solo <1..13>] — канал: переход сетью/авто/\n"
        "                        solo — локально без анонса (отладка)\n"
        "  scan                    — эфир по каналам (очки шума, меньше = тише)\n"
        "  uart [<baud> [tx rx]]   — UART к FC: бод и пины GPIO (в RAM; save+reboot)\n"
        "  led [on|off|auto|rgb <r> <g> <b>] — светодиод; без аргумента — статус\n"
        "  ask <id> <команда>     — выполнить команду консоли на узле 0x<id>\n"
        "  bridge                — сырой мост UART0<->ESP-NOW (OTA/PC-нода)\n"
        "  save                    — сохранить конфиг в NVS\n"
        "  reboot                  — перезагрузка\n");
}

void print_info(AppContext *ctx)
{
    const uint32_t up_s = now_ms() / 1000;
    out(
        "node 0x%04X  role=%s  channel=%u  uart=%s (baud %d, tx %d, rx %d)  led=%s\n"
        "fw_ver=%d  uptime=%02u:%02u:%02u  hello=%dms neighbor_timeout=%dms\n",
        ctx->cfg->node_id,
        ctx->cfg->role == Role::Air ? "air" : "ground",
        ctx->cfg->channel,
        ctx->cfg->uart_enabled ? "on" : "off", ctx->cfg->uart_baud,
        ctx->cfg->uart_tx_pin, ctx->cfg->uart_rx_pin,
        led_state_name(led_state()),
        CONFIG_BLIMP_FW_VER, static_cast<unsigned>(up_s / 3600),
        static_cast<unsigned>((up_s / 60) % 60),
        static_cast<unsigned>(up_s % 60),
        CONFIG_BLIMP_HELLO_PERIOD_MS, CONFIG_BLIMP_NEIGHBOR_TIMEOUT_MS);
}

void print_stats(AppContext *ctx)
{
    const blimp::net::NetStats &s = ctx->router->stats();
    out(
        "net: rx=%lu tx=%lu delivered=%lu fwd=%lu dup=%lu ttl_drop=%lu "
        "crc_err=%lu acked=%lu ack_sent=%lu retx=%lu fail=%lu\n",
        static_cast<unsigned long>(s.rx_frames),
        static_cast<unsigned long>(s.tx_frames),
        static_cast<unsigned long>(s.delivered),
        static_cast<unsigned long>(s.forwarded),
        static_cast<unsigned long>(s.dup_dropped),
        static_cast<unsigned long>(s.ttl_dropped),
        static_cast<unsigned long>(s.crc_errors),
        static_cast<unsigned long>(s.acked),
        static_cast<unsigned long>(s.ack_sent),
        static_cast<unsigned long>(s.retransmits),
        static_cast<unsigned long>(s.send_failed));
    if (ctx->espnow != nullptr) {
        const auto &e = ctx->espnow->stats();
        out("espnow: tx_ok=%lu tx_fail=%lu rx=%lu\n",
                    static_cast<unsigned long>(e.tx_ok),
                    static_cast<unsigned long>(e.tx_fail),
                    static_cast<unsigned long>(e.rx_frames));
    }
    if (ctx->uart != nullptr) {
        const auto &u = ctx->uart->stats();
        out("uart: tx_bytes=%lu tx_fail=%lu rx_bytes=%lu\n",
                    static_cast<unsigned long>(u.tx_bytes),
                    static_cast<unsigned long>(u.tx_fail),
                    static_cast<unsigned long>(u.rx_bytes));
    }
}

void print_neighbors(AppContext *ctx)
{
    const size_t n = ctx->router->neighbor_count();
    if (n == 0) {
        out("соседей нет (ждём HELLO)\n");
        return;
    }
    Neighbor nb;
    for (size_t i = 0; i < n; ++i) {
        if (ctx->router->neighbor(i, nb)) {
            out("  0x%04X  role=%u  app_ver=%u  hops=%u  seen %lu мс "
                        "назад (%lu HELLO)\n",
                        nb.node_id, nb.role, nb.app_ver, nb.hops,
                        static_cast<unsigned long>(now_ms() - nb.last_seen_ms),
                        static_cast<unsigned long>(nb.hello_count));
        }
    }
}

bool parse_node_id(const char *s, uint16_t *out)
{
    if (s == nullptr) {
        return false;
    }
    char *end = nullptr;
    const unsigned long v = std::strtoul(s, &end, 0);
    if (end == s || *end != '\0' || v > 0xFFFF) {
        return false;
    }
    *out = static_cast<uint16_t>(v);
    return true;
}

void cmd_ping(AppContext *ctx, const char *arg)
{
    uint16_t dst = 0;
    if (!parse_node_id(arg, &dst)) {
        out("usage: ping <id>\n");
        return;
    }
    const uint32_t ts = now_ms();
    const uint16_t seq = ctx->router->send(dst, kMsgPing,
                                           reinterpret_cast<const uint8_t *>(&ts),
                                           sizeof ts);
    out("ping → 0x%04X (seq %u)\n", dst, seq);
}

void cmd_echo(AppContext *ctx, const char *id_str, const char *text)
{
    uint16_t dst = 0;
    if (!parse_node_id(id_str, &dst) || text == nullptr) {
        out("usage: echo <id> <text>\n");
        return;
    }
    const size_t len = std::strlen(text);
    const uint16_t seq = ctx->router->send(dst, kMsgEcho,
                                           reinterpret_cast<const uint8_t *>(text),
                                           len);
    out("echo → 0x%04X (seq %u, %u байт)\n", dst, seq,
                static_cast<unsigned>(len));
}

void handle_led(AppContext *ctx, char *arg)
{
    (void)ctx;
    if (arg == nullptr || *arg == '\0') {
        out("led: %s [%s] (plain gpio %d, ws2812 gpio %d)\n",
                    led_state_name(led_state()),
                    led_is_manual() ? "manual" : "auto",
                    CONFIG_BLIMP_LED_GPIO, CONFIG_BLIMP_LED_WS2812_GPIO);
        return;
    }
    if (std::strcmp(arg, "on") == 0) {
        led_manual_on();
    } else if (std::strcmp(arg, "off") == 0) {
        led_manual_off();
    } else if (std::strcmp(arg, "auto") == 0) {
        led_auto();
    } else if (std::strncmp(arg, "rgb ", 4) == 0) {
        unsigned r = 0, g = 0, b = 0;
        if (std::sscanf(arg + 4, "%u %u %u", &r, &g, &b) == 3 && r < 256 &&
            g < 256 && b < 256) {
            led_manual_rgb(static_cast<uint8_t>(r), static_cast<uint8_t>(g),
                           static_cast<uint8_t>(b));
        } else {
            out("usage: led rgb <0..255> <0..255> <0..255>\n");
            return;
        }
    } else {
        out("usage: led [on|off|auto|rgb <r> <g> <b>]\n");
        return;
    }
    out("ok\n");
}

void bridge_rx(void *, const uint8_t *data, size_t len)  // из WiFi-задачи
{
    std::fwrite(data, 1, len, stdout);
    std::fflush(stdout);
}

volatile uint32_t g_bridge_last = 0;

// Сырой мост UART0 <-> ESP-NOW: для PC-сторона работает с эфиром напрямую
// (прошивка узлов по воздуху, OTA). Выход — по тишине 60 с (self-heal).
// Важно: кусок байтов UART — это НЕ радио-пакет; в эфир идёт только
// ЦЕЛЫЙ кадр blimpnet (сборка из потока — Parser ядра).
void run_bridge(AppContext *ctx)
{
    out("bridge: ok — сырой поток UART0 <-> ESP-NOW (выход: тишина 60 с)\n");
    std::fflush(stdout);
    if (ctx->espnow == nullptr) {
        out("bridge: радио не инициализировано\n> ");
        std::fflush(stdout);
        return;
    }
    ctx->espnow->set_bridge(&bridge_rx, nullptr);
    const int old_flags = fcntl(0, F_GETFL, 0);
    fcntl(0, F_SETFL, old_flags | O_NONBLOCK);
    g_bridge_last = now_ms();
    // Статика: парсер/буферы ~800 Б — в стек консоли это не влезает
    // (переполнение стека blimp_console — проверено на железе).
    static blimp::net::Parser parser;
    static uint8_t buf[256];
    static char tail[8];
    while (now_ms() - g_bridge_last < 60000) {
        const int n = read(0, buf, sizeof buf);
        if (n > 0) {
            g_bridge_last = now_ms();
            // Маркер выхода: текстовая строка — парсер её молча бросит
            // (не валидный кадр), в эфир не уйдёт.
            for (int i = 0; i < n; ++i) {
                std::memmove(tail, tail + 1, sizeof tail - 1);
                tail[sizeof tail - 1] = static_cast<char>(buf[i]);
            }
            if (std::strstr(tail, "exit") != nullptr) {
                break;
            }
            parser.feed(buf, static_cast<size_t>(n));
            blimp::net::Frame f;
            while (parser.pop(&f)) {
                static uint8_t frame[blimp::net::kMaxFrameLen];
                const size_t flen =
                    blimp::net::encode_frame(f, frame, sizeof frame);
                if (flen > 0) {
                    ctx->espnow->transmit(frame, flen);
                }
            }
            g_bridge_last = now_ms();
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    fcntl(0, F_SETFL, old_flags);
    ctx->espnow->set_bridge(nullptr, nullptr);
    out("\nbridge: стоп\n> ");
    std::fflush(stdout);
}

void cmd_ask(AppContext *ctx, const char *id_str, const char *text)
{
    uint16_t dst = 0;
    if (!parse_node_id(id_str, &dst) || text == nullptr || *text == '\0') {
        out("usage: ask <id> <команда>\n");
        return;
    }
    char resp[blimp::net::kMaxMessageLen];
    if (rpc_ask(*ctx->router, dst, text, resp, sizeof resp, 3000)) {
        out("%s", resp);
    } else {
        out("нет ответа от 0x%04X\n", dst);
    }
}

// UART к FC (транспорт blimpnet): показ/смена бода и пинов GPIO.
// Синтаксис: uart [<baud> [tx rx]] — пины меняются строго парой;
// без аргументов — текущая конфигурация. В RAM; save+reboot — в NVS.
void handle_uart(AppContext *ctx, char *arg)
{
    NodeConfig &cfg = *ctx->cfg;
    if (arg == nullptr || *arg == '\0') {
        out("uart: %s  tx=%d  rx=%d  baud=%d\n",
            cfg.uart_enabled ? "on" : "off", cfg.uart_tx_pin, cfg.uart_rx_pin,
            cfg.uart_baud);
        return;
    }
    long baud = 0;
    long tx = 0;
    long rx = 0;
    const int n = std::sscanf(arg, "%ld %ld %ld", &baud, &tx, &rx);
    const bool baud_ok = n >= 1 && baud > 0 && baud <= 2000000;
    // Пины: GPIO 0..48, кроме flash 26..32 (заведомо нерабочая раскладка),
    // tx и rx — разные. Пины меняются строго парой.
    const bool pins_ok =
        n == 1 || (n == 3 && tx >= 0 && tx <= 48 && rx >= 0 && rx <= 48 &&
                   tx != rx && (tx < 26 || tx > 32) && (rx < 26 || rx > 32));
    if (!baud_ok || !pins_ok) {
        out("usage: uart [<baud> [tx rx]]  (GPIO 0..48 без 26..32, tx != rx)\n");
        return;
    }
    cfg.uart_baud = static_cast<int>(baud);
    if (n == 3) {
        cfg.uart_tx_pin = static_cast<int>(tx);
        cfg.uart_rx_pin = static_cast<int>(rx);
    }
    out("uart: baud=%d tx=%d rx=%d (save + reboot)\n", cfg.uart_baud,
        cfg.uart_tx_pin, cfg.uart_rx_pin);
}

// Сырая отправка blimpnet-сообщения (отладка/инъекция кадров):
//   tx <id> <type> [<hex payload>]  — id/тип — dec или 0x hex; payload — hex
// без пробелов (до kMaxPayload Б, буфер строки — 256). Инструмент проверки
// пути net->MAVLink на FC (TELEMETRY с MAVLink внутри, см.
// net_mavlink_bridge.hpp) и диагностики цепи.
void cmd_tx(AppContext *ctx, char *arg)
{
    if (arg == nullptr || *arg == '\0') {
        out("usage: tx <id> <type> [<hex>]  (hex — без пробелов)\n");
        return;
    }
    char *end = nullptr;
    const unsigned long dst = std::strtoul(arg, &end, 0);
    if (end == arg || dst > 0xFFFF) {
        out("usage: tx <id> <type> [<hex>]\n");
        return;
    }
    while (*end == ' ') {
        ++end;
    }
    char *end2 = nullptr;
    const unsigned long type = std::strtoul(end, &end2, 0);
    if (end2 == end || type > 0xFF) {
        out("usage: tx <id> <type> [<hex>]\n");
        return;
    }
    while (*end2 == ' ') {
        ++end2;
    }
    uint8_t payload[blimp::net::kMaxPayload];
    size_t len = 0;
    const char *hex = end2;
    while (hex[0] != '\0') {
        if (hex[1] == '\0' || len >= sizeof payload) {
            out("usage: tx <id> <type> [<hex>]  (чётный hex, до %u Б)\n",
                static_cast<unsigned>(sizeof payload));
            return;
        }
        char pair[3] = {hex[0], hex[1], '\0'};
        char *end3 = nullptr;
        const unsigned long b = std::strtoul(pair, &end3, 16);
        if (end3 != pair + 2) {
            out("usage: tx <id> <type> [<hex>]  (hex — без пробелов)\n");
            return;
        }
        payload[len++] = static_cast<uint8_t>(b);
        hex += 2;
    }
    const uint16_t seq = ctx->router->send(static_cast<uint16_t>(dst),
                                           static_cast<uint8_t>(type), payload,
                                           len);
    out("tx -> 0x%04X type=0x%02X seq %u (%u Б)\n", static_cast<unsigned>(dst),
        static_cast<unsigned>(type), static_cast<unsigned>(seq),
        static_cast<unsigned>(len));
}

void handle_line(AppContext *ctx, char *line)
{
    // Первое слово — команда, остальное — аргументы (на месте).
    char *arg1 = std::strchr(line, ' ');
    if (arg1 != nullptr) {
        *arg1++ = '\0';
        while (*arg1 == ' ') {
            ++arg1;
        }
    }

    if (std::strcmp(line, "help") == 0) {
        print_help();
    } else if (std::strcmp(line, "info") == 0) {
        print_info(ctx);
    } else if (std::strcmp(line, "stats") == 0) {
        print_stats(ctx);
    } else if (std::strcmp(line, "neighbors") == 0) {
        print_neighbors(ctx);
    } else if (std::strcmp(line, "ping") == 0) {
        cmd_ping(ctx, arg1);
    } else if (std::strcmp(line, "echo") == 0) {
        char *text = arg1 != nullptr ? std::strchr(arg1, ' ') : nullptr;
        if (text != nullptr) {
            *text++ = '\0';
        }
        cmd_echo(ctx, arg1, text);
    } else if (std::strcmp(line, "tx") == 0) {
        cmd_tx(ctx, arg1);
    } else if (std::strcmp(line, "id") == 0) {
        uint16_t id = 0;
        if (parse_node_id(arg1, &id)) {
            ctx->cfg->node_id = id;
            out("node id = 0x%04X (save + reboot)\n", id);
        } else {
            out("usage: id <n>\n");
        }
    } else if (std::strcmp(line, "role") == 0) {
        if (arg1 != nullptr && std::strcmp(arg1, "air") == 0) {
            ctx->cfg->role = Role::Air;
        } else if (arg1 != nullptr && std::strcmp(arg1, "ground") == 0) {
            ctx->cfg->role = Role::Ground;
        } else {
            out("usage: role <air|ground>\n");
            return;
        }
        out("role = %s (save + reboot)\n",
                    ctx->cfg->role == Role::Air ? "air" : "ground");
    } else if (std::strcmp(line, "chan") == 0) {
        if (arg1 == nullptr || *arg1 == '\0') {
            channel_mgr_print();
        } else if (std::strncmp(arg1, "auto ", 5) == 0) {
            const char *v = arg1 + 5;
            if (std::strcmp(v, "on") == 0 || std::strcmp(v, "off") == 0) {
                channel_mgr_set_auto(v[1] == 'n');
                out("ok (сохранено)\n");
            } else {
                out("usage: chan auto <on|off>\n");
            }
        } else if (std::strncmp(arg1, "solo ", 5) == 0) {
            char *end = nullptr;
            const long ch = std::strtol(arg1 + 5, &end, 10);
            if (end == arg1 + 5 || ch < 1 || ch > 13) {
                out("usage: chan solo <1..13>\n");
            } else if (channel_mgr_solo(static_cast<uint8_t>(ch))) {
                out("локально: channel %ld (без анонса)\n", ch);
            } else {
                out("не получилось\n");
            }
        } else {
            char *end = nullptr;
            const long ch = std::strtol(arg1, &end, 10);
            if (end == arg1 || ch < 1 || ch > 13) {
                out("usage: chan <1..13>\n");
            } else if (channel_mgr_jump(static_cast<uint8_t>(ch))) {
                out("переход на канал %ld: анонс всем, через 1.5 с\n", ch);
            } else {
                out("не получилось (уже на этом канале)\n");
            }
        }
    } else if (std::strcmp(line, "scan") == 0) {
        channel_mgr_print();
    } else if (std::strcmp(line, "uart") == 0) {
        handle_uart(ctx, arg1);
    } else if (std::strcmp(line, "led") == 0) {
        handle_led(ctx, arg1);
    } else if (std::strcmp(line, "bridge") == 0) {
        ctx->bridge_requested = true;
    } else if (std::strcmp(line, "ask") == 0) {
        char *text = arg1 != nullptr ? std::strchr(arg1, ' ') : nullptr;
        if (text != nullptr) {
            *text++ = '\0';
        }
        cmd_ask(ctx, arg1, text);
    } else if (std::strcmp(line, "save") == 0) {
        out(config_save(*ctx->cfg) ? "сохранено в NVS\n"
                                           : "ошибка записи NVS\n");
    } else if (std::strcmp(line, "reboot") == 0) {
        out("reboot...\n");
        esp_restart();
    } else if (line[0] != '\0') {
        // Анти-флуд: без эхо содержимого и не чаще 2 раз/с — спам мусорных
        // «команд» раньше заливал консоль и ронял узел (busy-poll TX).
        static uint32_t last_unknown_ms = 0;
        const uint32_t t = now_ms();
        if (t - last_unknown_ms >= 500) {
            last_unknown_ms = t;
            out("неизвестная команда (help)\n");
        }
    }
}

void console_task(void *arg)
{
    AppContext *ctx = static_cast<AppContext *>(arg);
    char line[256];
    out("blimp node console ready (help)\n> ");
    std::fflush(stdout);
    for (;;) {
        if (std::fgets(line, sizeof line, stdin) == nullptr) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        line[strcspn(line, "\r\n")] = '\0';
        if (!is_text_line(line)) {
            continue;  // бинарный мусор (чужие протоколы) — молча отбрасываем
        }
        exec_lock();
        handle_line(ctx, line);
        if (ctx->bridge_requested) {
            ctx->bridge_requested = false;
            exec_unlock();
            run_bridge(ctx);  // надолго: до тишины 60 с
            continue;
        }
        out("> ");
        std::fflush(stdout);
        exec_unlock();
    }
}

}  // namespace

size_t console_exec(AppContext *ctx, const char *cmd, char *out_buf, size_t cap)
{
    // Выполнить команду консоли с захватом вывода (RPC-сервер). В консоль
    // при этом ничего не пишется.
    exec_lock();
    g_out_buf = out_buf;
    g_out_len = 0;
    g_out_cap = cap;
    if (out_buf != nullptr && cap > 0) {
        out_buf[0] = '\0';
    }
    char line[256];
    std::snprintf(line, sizeof line, "%s", cmd != nullptr ? cmd : "");
    handle_line(ctx, line);
    const size_t len = g_out_len;
    g_out_buf = nullptr;
    g_out_len = 0;
    g_out_cap = 0;
    exec_unlock();
    return len;
}

void console_start(AppContext *ctx)
{
    xTaskCreate(&console_task, "blimp_console", 8192, ctx, 5, nullptr);
}

}  // namespace blimp::node
