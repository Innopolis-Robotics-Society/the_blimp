// Светодиод состояния ESP-узла (см. led_status.hpp).

#include "led_status.hpp"

#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "led_ws2812.hpp"

namespace blimp::node {

namespace {

constexpr const char *kTag = "led";

// Полупериоды мигания, мс.
constexpr uint32_t kFaultHalfPeriodMs = 50;   // 10 Гц
constexpr uint32_t kAloneHalfPeriodMs = 500;  // 1 Гц
// Linked (plain): double-blink раз в 2 с (полярность не важна — всё мигающее).
constexpr uint32_t kLinkedCycleMs = 2000;

LedState g_state = LedState::Fault;

// Ручной режим (консоль led ...): переопределяет паттерны до led auto.
bool g_manual = false;
bool g_manual_plain_on = false;
uint8_t g_manual_r = 0;
uint8_t g_manual_g = 0;
uint8_t g_manual_b = 0;

// Кеш последних значений (RMT-запись только при изменении).
int g_last_plain = -1;  // -1: ещё не писали
int8_t g_last_r = -1, g_last_g = -1, g_last_b = -1;

#if CONFIG_BLIMP_LED_GPIO >= 0
void write_plain(bool on)
{
    if (static_cast<int>(on) == g_last_plain) {
        return;
    }
    g_last_plain = on ? 1 : 0;
#ifdef CONFIG_BLIMP_LED_ACTIVE_LOW
    gpio_set_level(static_cast<gpio_num_t>(CONFIG_BLIMP_LED_GPIO), on ? 0 : 1);
#else
    gpio_set_level(static_cast<gpio_num_t>(CONFIG_BLIMP_LED_GPIO), on ? 1 : 0);
#endif
}
#else
void write_plain(bool on)
{
    (void)on;
}
#endif

void write_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (r == g_last_r && g == g_last_g && b == g_last_b) {
        return;
    }
    g_last_r = static_cast<int8_t>(r);
    g_last_g = static_cast<int8_t>(g);
    g_last_b = static_cast<int8_t>(b);
    ws2812_write(r, g, b);
}

}  // namespace

void led_init()
{
#if CONFIG_BLIMP_LED_GPIO >= 0
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = 1ULL << CONFIG_BLIMP_LED_GPIO;
    cfg.mode = GPIO_MODE_OUTPUT;
    gpio_config(&cfg);
    write_plain(false);
#ifdef CONFIG_BLIMP_LED_ACTIVE_LOW
    ESP_LOGI(kTag, "plain: gpio %d, active-low", CONFIG_BLIMP_LED_GPIO);
#else
    ESP_LOGI(kTag, "plain: gpio %d", CONFIG_BLIMP_LED_GPIO);
#endif
#endif

#if CONFIG_BLIMP_LED_WS2812_GPIO >= 0
    if (!ws2812_init(CONFIG_BLIMP_LED_WS2812_GPIO)) {
        ESP_LOGW(kTag, "ws2812: gpio %d не поднялся",
                 CONFIG_BLIMP_LED_WS2812_GPIO);
    }
#endif

#if CONFIG_BLIMP_LED_GPIO < 0 && CONFIG_BLIMP_LED_WS2812_GPIO < 0
    ESP_LOGI(kTag, "светодиоды выключены в Kconfig");
#endif
}

void led_set_state(LedState state)
{
    if (state == g_state) {
        return;
    }
    g_state = state;
    ESP_LOGI(kTag, "state -> %s%s", led_state_name(state),
             g_manual ? " (manual)" : "");
}

void led_tick(uint32_t now_ms)
{
    if (g_manual) {
        write_plain(g_manual_plain_on);
        write_rgb(g_manual_r, g_manual_g, g_manual_b);
        return;
    }

    bool plain_on = false;
    switch (g_state) {
    case LedState::Fault:
        plain_on = (now_ms / kFaultHalfPeriodMs) % 2 == 0;
        write_rgb(plain_on ? 255 : 0, 0, 0);  // красный
        break;
    case LedState::Alone:
        plain_on = (now_ms / kAloneHalfPeriodMs) % 2 == 0;
        write_rgb(0, 0, plain_on ? 255 : 0);  // синий
        break;
    case LedState::Linked: {
        const uint32_t p = now_ms % kLinkedCycleMs;
        plain_on = p < 100 || (p >= 200 && p < 300);  // double-blink
        write_rgb(0, 128, 0);                        // зелёный сплошной
        break;
    }
    }
    write_plain(plain_on);
}

LedState led_state()
{
    return g_state;
}

const char *led_state_name(LedState state)
{
    switch (state) {
    case LedState::Fault:
        return "fault";
    case LedState::Alone:
        return "alone";
    case LedState::Linked:
        return "linked";
    }
    return "?";
}

void led_manual_on()
{
    g_manual = true;
    g_manual_plain_on = true;
    g_manual_r = g_manual_g = g_manual_b = 255;
    ESP_LOGI(kTag, "manual: on (белый)");
}

void led_manual_off()
{
    g_manual = true;
    g_manual_plain_on = false;
    g_manual_r = g_manual_g = g_manual_b = 0;
    ESP_LOGI(kTag, "manual: off");
}

void led_manual_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    g_manual = true;
    g_manual_plain_on = true;
    g_manual_r = r;
    g_manual_g = g;
    g_manual_b = b;
    ESP_LOGI(kTag, "manual: rgb %u %u %u", r, g, b);
}

void led_auto()
{
    g_manual = false;
    // Сброс кеша — паттерн допишется на следующем tick().
    g_last_plain = -1;
    g_last_r = g_last_g = g_last_b = -1;
    ESP_LOGI(kTag, "auto: state %s", led_state_name(g_state));
}

bool led_is_manual()
{
    return g_manual;
}

}  // namespace blimp::node
