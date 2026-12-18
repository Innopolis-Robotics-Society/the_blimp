// Менеджер канала ESP-NOW (см. channel_mgr.hpp).

#include "channel_mgr.hpp"

#include <cstdio>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"

#include "core/net/net_node.hpp"
#include "util_time.hpp"

namespace blimp::node {

namespace {

constexpr const char *kTag = "chan";

using blimp::net::kChannelSwitchLen;
using blimp::net::kMsgChannelSwitch;
using blimp::net::kNodeBroadcast;
using blimp::net::make_channel_switch;
using blimp::net::Neighbor;

// Параметры политики (консервативно: редко, коротко, с запасом).
constexpr uint32_t kScanIntervalMs = 10000;       // один кандидат за раз
constexpr uint32_t kScanDwellMinMs = 40;          // короткий дуэлл скана
constexpr uint32_t kScanDwellMaxMs = 80;          // (< бюджета 400 мс)
constexpr uint32_t kScanMaxAgeMs = 120000;        // свежесть оценок каналов
constexpr uint32_t kHealthWindowMs = 5000;        // окно оценки линка
constexpr uint32_t kLossBadPercent = 50;          // пропуски HELLO, % — беда
constexpr int kScoreMargin = 60;                  // запас очков для переезда
constexpr uint32_t kMinSwitchIntervalMs = 60000;  // анти-флап
constexpr uint32_t kSeekAfterMs = 15000;          // одиночный → искать сеть
constexpr uint32_t kSeekDwellMs = 2000;           // выдержка на чужом канале
constexpr uint32_t kSeekHomeDwellMs = 8000;       // выдержка на «домашнем»
constexpr uint16_t kSwitchDelayMs = 1500;         // анонс → переезд
constexpr uint32_t kJumpRepeatMs = 300;           // интервал повторов анонса
constexpr int kJumpRepeats = 3;
constexpr size_t kMaxScanAps = 16;

struct Score {
    int value = 0;  // очки шума: меньше — тише
    uint32_t measured_at = 0;
    bool valid = false;
};

struct HealthSlot {
    uint16_t node_id = 0;
    uint32_t hello_count = 0;
};

struct Mgr {
    ChannelMgrConfig cfg;
    EspNowTransport *radio = nullptr;
    blimp::net::Router *router = nullptr;
    NodeConfig *node_cfg = nullptr;

    // Отложенное переключение (анонс/ручная команда/решение координатора).
    bool pending = false;
    uint8_t pending_channel = 0;
    uint32_t pending_at = 0;

    // Повторы анонса CHANNEL_SWITCH (broadcast).
    bool jump_active = false;
    uint8_t jump_channel = 0;
    int jump_sends_left = 0;
    uint32_t jump_next_send = 0;

    uint32_t last_switch_ms = 0;

    // Сканы эфира: scores[канал 1..13].
    Score scores[14];
    uint8_t scan_next = 1;
    uint32_t next_scan_ms = 0;

    // Здоровье линка: пропуски HELLO по окну (по худшему соседу).
    HealthSlot health[blimp::net::Router::kMaxNeighbors];
    uint32_t window_start = 0;
    uint32_t loss_percent = 0;

    // Поиск сети одиночкой.
    bool seeking = false;
    uint32_t seek_until = 0;
    uint32_t last_neighbor_ms = 0;
};

Mgr g;
SemaphoreHandle_t g_mutex = nullptr;  // рекурсивный: jump вызывается и из
                                       // tick, и снаружи

struct Lock {
    Lock()
    {
        if (g_mutex != nullptr) {
            xSemaphoreTakeRecursive(g_mutex, portMAX_DELAY);
        }
    }
    ~Lock()
    {
        if (g_mutex != nullptr) {
            xSemaphoreGiveRecursive(g_mutex);
        }
    }
};

uint32_t expected_hellos()
{
    return kHealthWindowMs / CONFIG_BLIMP_HELLO_PERIOD_MS;
}

// Переезд на канал: радио + NVS + сброс оценок.
void do_switch(uint8_t channel, uint32_t now)
{
    if (g.radio == nullptr || !g.radio->set_channel(channel)) {
        ESP_LOGE(kTag, "switch to %u failed", channel);
        return;
    }
    ESP_LOGI(kTag, "switch: channel %u", channel);
    if (g.node_cfg != nullptr && g.node_cfg->channel != channel) {
        g.node_cfg->channel = channel;
        config_save(*g.node_cfg);
    }
    g.cfg.home_channel = channel;
    g.last_switch_ms = now;
    g.loss_percent = 0;
    for (auto &s : g.health) {
        s = HealthSlot{};
    }
}

// Промер одного канала: короткий активный скан, очки шума по AP на канале
// (сумма rssi+100 по всем AP; 0 AP — канал тихий). Блокируется на дуэлл.
int measure_channel(uint8_t channel, uint32_t now)
{
    wifi_scan_config_t scfg = {};
    scfg.channel = channel;
    scfg.show_hidden = false;
    scfg.scan_time.active.min = kScanDwellMinMs;
    scfg.scan_time.active.max = kScanDwellMaxMs;

    if (esp_wifi_scan_start(&scfg, true) != ESP_OK) {
        return -1;
    }
    uint16_t n = 0;
    esp_wifi_scan_get_ap_num(&n);
    wifi_ap_record_t aps[kMaxScanAps];
    uint16_t got = n > kMaxScanAps ? static_cast<uint16_t>(kMaxScanAps) : n;
    if (got > 0) {
        esp_wifi_scan_get_ap_records(&got, aps);
    }
    esp_wifi_clear_ap_list();

    int score = 0;
    for (uint16_t i = 0; i < got; ++i) {
        score += aps[i].rssi + 100;  // -30 дБм → 70 очков шума
    }
    g.scores[channel].value = score;
    g.scores[channel].measured_at = now;
    g.scores[channel].valid = true;
    return score;
}

// Окно здоровья: пропуски HELLO = потери в эфире (наш трафик — маркер).
void health_roll()
{
    const uint32_t expected = expected_hellos();
    if (expected == 0) {
        return;
    }
    uint32_t worst = 0;
    const size_t n = g.router->neighbor_count();
    for (size_t i = 0; i < n; ++i) {
        Neighbor nb;
        if (!g.router->neighbor(i, nb)) {
            continue;
        }
        HealthSlot *slot = nullptr;
        for (auto &s : g.health) {
            if (s.node_id == nb.node_id) {
                slot = &s;
                break;
            }
        }
        const bool fresh = slot != nullptr;
        if (!fresh) {
            for (auto &s : g.health) {
                if (s.node_id == 0) {
                    slot = &s;
                    break;
                }
            }
        }
        if (slot == nullptr) {
            continue;
        }
        const uint32_t delta = nb.hello_count - slot->hello_count;
        slot->node_id = nb.node_id;
        slot->hello_count = nb.hello_count;
        if (!fresh) {
            continue;  // нет истории для этого соседа
        }
        const uint32_t got = delta > expected ? expected : delta;
        const uint32_t loss = 100 - got * 100 / expected;
        if (loss > worst) {
            worst = loss;
        }
    }
    g.loss_percent = worst;
}

}  // namespace

void channel_mgr_init(const ChannelMgrConfig &cfg, EspNowTransport *radio,
                      blimp::net::Router *router, NodeConfig *node_cfg)
{
    g = Mgr{};
    g.cfg = cfg;
    g.radio = radio;
    g.router = router;
    g.node_cfg = node_cfg;
    const uint32_t t = now_ms();
    g.last_neighbor_ms = t;
    g.window_start = t;
    if (g_mutex == nullptr) {
        g_mutex = xSemaphoreCreateRecursiveMutex();
    }
    ESP_LOGI(kTag, "up: channel %u, auto=%s, role=%s", cfg.home_channel,
             cfg.auto_enabled ? "on" : "off",
             cfg.coordinator ? "coordinator" : "node");
}

void channel_mgr_tick(uint32_t now)
{
    Lock lock;

    // 1. Отложенное переключение (срок вышел).
    if (g.pending && now >= g.pending_at) {
        g.pending = false;
        do_switch(g.pending_channel, now);
    }

    // 2. Повторы анонса CHANNEL_SWITCH.
    if (g.jump_active && now >= g.jump_next_send) {
        uint8_t payload[kChannelSwitchLen];
        make_channel_switch(payload, sizeof payload, g.jump_channel,
                            kSwitchDelayMs);
        g.router->send(kNodeBroadcast, kMsgChannelSwitch, payload,
                       sizeof payload);
        --g.jump_sends_left;
        if (g.jump_sends_left > 0) {
            g.jump_next_send = now + kJumpRepeatMs;
        } else {
            g.jump_active = false;
        }
    }

    // 3. Окно здоровья линка.
    if (now - g.window_start >= kHealthWindowMs) {
        g.window_start = now;
        health_roll();
    }

    // 4. Поиск сети одиночкой (не координатор — координатор якорь).
    if (g.cfg.auto_enabled && !g.cfg.coordinator && g.radio != nullptr) {
        if (g.router->neighbor_count() > 0) {
            g.last_neighbor_ms = now;
            if (g.seeking) {
                g.seeking = false;
                if (g.cfg.home_channel != g.radio->channel()) {
                    g.cfg.home_channel = g.radio->channel();
                    if (g.node_cfg != nullptr) {
                        g.node_cfg->channel = g.cfg.home_channel;
                        config_save(*g.node_cfg);
                    }
                }
                ESP_LOGI(kTag, "seek: сеть найдена, channel %u",
                         g.radio->channel());
            }
        } else if (!g.seeking && now - g.last_neighbor_ms >= kSeekAfterMs) {
            g.seeking = true;
            g.seek_until = now;  // прыгаем немедленно
            ESP_LOGI(kTag, "seek: соседей нет — ищу сеть");
        }

        if (g.seeking && now >= g.seek_until && !g.pending) {
            const uint8_t next = static_cast<uint8_t>(
                g.radio->channel() == 13 ? 1 : g.radio->channel() + 1);
            const uint32_t dwell =
                next == g.cfg.home_channel ? kSeekHomeDwellMs : kSeekDwellMs;
            g.radio->set_channel(next);
            g.seek_until = now + dwell;
            g.window_start = now;
            for (auto &s : g.health) {
                s = HealthSlot{};
            }
            ESP_LOGI(kTag, "seek: channel %u (%lu мс)", next,
                     static_cast<unsigned long>(dwell));
        }
    }

    // 5. Сканы эфира: один кандидат за раз (редко и коротко).
    if (g.cfg.auto_enabled && g.radio != nullptr && now >= g.next_scan_ms) {
        measure_channel(g.scan_next, now);
        g.scan_next = g.scan_next == 13 ? 1 : static_cast<uint8_t>(g.scan_next + 1);
        g.next_scan_ms = now + kScanIntervalMs;
    }

    // 6. Решение координатора: текущий канал плохой и есть заметно лучший.
    if (g.cfg.auto_enabled && g.cfg.coordinator && !g.pending && !g.jump_active &&
        g.radio != nullptr &&
        now - g.last_switch_ms >= kMinSwitchIntervalMs) {
        int best = -1;
        int best_score = 0;
        bool have_cur = false;
        int cur_score = 0;
        for (int ch = 1; ch <= 13; ++ch) {
            const Score &s = g.scores[ch];
            if (!s.valid || now - s.measured_at > kScanMaxAgeMs) {
                continue;
            }
            if (ch == g.radio->channel()) {
                have_cur = true;
                cur_score = s.value;
            }
            if (best < 0 || s.value < best_score) {
                best = ch;
                best_score = s.value;
            }
        }
        if (best > 0 && best != g.radio->channel()) {
            const bool loss_bad = g.loss_percent > kLossBadPercent;
            const bool score_bad =
                have_cur && cur_score > best_score + kScoreMargin;
            if (loss_bad || score_bad) {
                ESP_LOGW(kTag,
                         "канал %u плохой (loss %lu%%, score %d vs %d) → %d",
                         g.radio->channel(),
                         static_cast<unsigned long>(g.loss_percent), cur_score,
                         best_score, best);
                channel_mgr_jump(static_cast<uint8_t>(best));
            }
        }
    }
}

void channel_mgr_on_switch(void *ctx, uint8_t channel, uint16_t delay_ms)
{
    (void)ctx;
    Lock lock;
    if (channel < 1 || channel > 13 || g.radio == nullptr) {
        return;
    }
    if (delay_ms < 100) {
        delay_ms = 100;
    }
    if (delay_ms > 20000) {
        delay_ms = 20000;
    }
    if (channel == g.radio->channel()) {
        return;  // уже там
    }
    if (g.pending && g.pending_channel != channel) {
        ESP_LOGW(kTag, "switch: уже запланирован %u, игнорирую %u",
                 g.pending_channel, channel);
        return;
    }
    g.pending = true;
    g.pending_channel = channel;
    g.pending_at = now_ms() + delay_ms;
    g.seeking = false;  // сигнал: сеть жива и командует
    ESP_LOGI(kTag, "switch: анонс channel %u через %u мс", channel, delay_ms);
}

bool channel_mgr_jump(uint8_t channel)
{
    Lock lock;
    if (channel < 1 || channel > 13 || g.radio == nullptr || g.router == nullptr) {
        return false;
    }
    if (channel == g.radio->channel() && !g.pending) {
        return false;  // уже там
    }
    const uint32_t now = now_ms();
    g.jump_active = true;
    g.jump_channel = channel;
    g.jump_sends_left = kJumpRepeats;
    g.jump_next_send = now;
    g.pending = true;
    g.pending_channel = channel;
    g.pending_at = now + kSwitchDelayMs;
    ESP_LOGI(kTag, "jump: channel %u (аннонс ×%d, переезд через %u мс)",
             channel, kJumpRepeats, kSwitchDelayMs);
    return true;
}

void channel_mgr_set_auto(bool on)
{
    Lock lock;
    g.cfg.auto_enabled = on;
    if (g.node_cfg != nullptr) {
        g.node_cfg->chan_auto = on;
        config_save(*g.node_cfg);
    }
    ESP_LOGI(kTag, "auto -> %s", on ? "on" : "off");
}

bool channel_mgr_solo(uint8_t channel)
{
    Lock lock;
    if (channel < 1 || channel > 13 || g.radio == nullptr) {
        return false;
    }
    if (channel == g.radio->channel()) {
        return false;
    }
    do_switch(channel, now_ms());
    return true;
}

bool channel_mgr_auto()
{
    return g.cfg.auto_enabled;
}

uint8_t channel_mgr_channel()
{
    return g.radio != nullptr ? g.radio->channel() : 0;
}

void channel_mgr_print()
{
    Lock lock;
    std::printf("channel %u  auto=%s  role=%s  loss=%lu%%%s\n",
                g.radio != nullptr ? g.radio->channel() : 0,
                g.cfg.auto_enabled ? "on" : "off",
                g.cfg.coordinator ? "coordinator" : "node",
                static_cast<unsigned long>(g.loss_percent),
                g.seeking ? "  [seek: ищу сеть]" : "");
    std::printf("эфир (очки шума, меньше = тише; «*» — текущий):\n");
    for (int ch = 1; ch <= 13; ++ch) {
        const Score &s = g.scores[ch];
        if (s.valid) {
            std::printf("  ch %2d: %4d  (%lu с назад)%s\n", ch, s.value,
                        static_cast<unsigned long>(
                            (now_ms() - s.measured_at) / 1000),
                        ch == (g.radio ? g.radio->channel() : 0) ? " *" : "");
        } else {
            std::printf("  ch %2d:    —\n", ch);
        }
    }
}

}  // namespace blimp::node
