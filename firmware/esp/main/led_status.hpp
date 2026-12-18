#pragma once

// Светодиод состояния ESP-узла blimpnet (индикация без консоли).
// Два возможных канала (Kconfig, можно оба — зажигается что есть):
//   - обычный GPIO-светодиод (BLIMP_LED_GPIO, полярность BLIMP_LED_ACTIVE_LOW);
//   - WS2812-RGB (BLIMP_LED_WS2812_GPIO) — цветом.
//
// Состояния и паттерны (ритм одинаков для обоих каналов, у plain всё
// мигающее — полярность не важна):
//   Fault  — радио не поднялось: мигает 10 Гц, RGB красный
//   Alone  — жив, соседей нет: мигает 1 Гц, RGB синий
//   Linked — есть соседи (HELLO): double-blink раз в 2 с, RGB зелёный сплошной
//
// Ручной режим (консоль: led on|off|rgb) — для поиска светодиода на плате;
// возврат в авто — led auto.

#include <cstdint>

namespace blimp::node {

enum class LedState : uint8_t {
    Fault = 0,
    Alone = 1,
    Linked = 2,
};

// Настройка GPIO/RMT (вызывается один раз при старте).
void led_init();

// Смена состояния (логируется только при реальном переходе).
void led_set_state(LedState state);

// Шаг паттерна: вызывать из суперцикла с монотонным временем.
void led_tick(uint32_t now_ms);

LedState led_state();
const char *led_state_name(LedState state);

// ---- Ручной режим (диагностика железа) ----

void led_manual_on();                         // plain горит, RGB белый
void led_manual_off();                        // всё выключено
void led_manual_rgb(uint8_t r, uint8_t g, uint8_t b);  // RGB цвет, plain горит
void led_auto();                              // вернуть управление состояниям
bool led_is_manual();

}  // namespace blimp::node
