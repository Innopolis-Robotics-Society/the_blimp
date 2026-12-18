#pragma once

// Менеджер канала ESP-NOW: сеть сама находит тихий канал и переключается
// целиком (все узлы синхронно — иначе сеть расколется).
//
// Механика (см. CHANNEL_SWITCH 0x05 в core/net/net_node.hpp):
//   - координатор (роль ground) промеряет эфир короткими сканами по одному
//     каналу (~80 мс — укладывается в бюджет потери соседа 400 мс), следит
//     за качеством линка (пропуски HELLO) и при беде анонсирует
//     CHANNEL_SWITCH (broadcast, повторы) — все узлы переезжают через
//     delay_ms после приёма;
//   - узел без соседей >15 с (пропустил анонс, ребут со старым NVS) входит
//     в режим поиска и прыгает по каналам, пока не найдёт сеть;
//   - координатор не ищет — он якорь сети;
//   - выбранный канал сохраняется в NVS (переживает ребут).
//
// Всё редкое и короткое: duty cycle минимален (приоритет RC-эфира ELRS).

#include <cstdint>

#include "core/net/net_router.hpp"

#include "node_config.hpp"
#include "transport_espnow.hpp"

namespace blimp::node {

struct ChannelMgrConfig {
    bool auto_enabled = true;  // авто-выбор канала (NVS chan_auto)
    bool coordinator = false;  // роль ground: арбитр канала, не ищет сеть
    uint8_t home_channel = 1;  // стартовый/якорный канал (NVS channel)
};

// Инициализация (вызывается один раз при старте).
void channel_mgr_init(const ChannelMgrConfig &cfg, EspNowTransport *radio,
                      blimp::net::Router *router, NodeConfig *node_cfg);

// Шаг менеджера: вызывать из суперцикла с монотонным временем.
void channel_mgr_tick(uint32_t now_ms);

// Колбэк NodeApp (подходит под ChannelSwitchFn): анонс CHANNEL_SWITCH.
void channel_mgr_on_switch(void *ctx, uint8_t channel, uint16_t delay_ms);

// Координированный переход на канал (консоль chan N / решение координатора):
// анонс всем + самому через delay. false — занят/канал некорректен.
bool channel_mgr_jump(uint8_t channel);

// Локальный переход БЕЗ анонса (отладка/стенд: эмуляция пропущенного
// переключения — узел-одиночка должен найти сеть сам через seek).
bool channel_mgr_solo(uint8_t channel);

// Авто-режим (переключается на лету, состояние пишется в NVS при переезде).
void channel_mgr_set_auto(bool on);
bool channel_mgr_auto();

uint8_t channel_mgr_channel();

// Состояние + таблица сканов эфира (консоль: scan).
void channel_mgr_print();

}  // namespace blimp::node
