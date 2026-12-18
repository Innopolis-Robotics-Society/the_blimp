#pragma once

// OTA-приём по blimpnet (FILE_START/FILE_CHUNK/FILE_END, 0x30..0x32;
// см. core/net/net_ota.hpp и docs/p2p-network.md).
//
// Образ приходит от узла-источника (обычно база/PC через мост `bridge`)
// кадрами с need_ack (ядро само ACK'ает и ретранслирует). Обработка идёт
// в ОТДЕЛЬНОЙ задаче: esp_ota_begin стирает слот секунды — не в радио- и
// не в суперцикле (урок task watchdog). Запись — в неактивный OTA-слот;
// переключение загрузки — только после проверки crc32 и esp_ota_end.

#include <cstdint>

#include "core/net/net_router.hpp"

namespace blimp::node {

// Инициализация (router — для ответов FILE_END-статусом).
void ota_init(blimp::net::Router *router);

// FILE_* из deliver-колбэка (WiFi/UART-задача): копируются в очередь.
void ota_on_message(const blimp::net::Message &msg);

// Идёт ли приём образа (консоль/диагностика).
bool ota_busy();

}  // namespace blimp::node
