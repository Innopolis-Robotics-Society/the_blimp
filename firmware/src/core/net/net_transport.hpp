#pragma once

// blimpnet: абстракция транспорта.
// Спецификация: docs/p2p-network.md.
//
// Ядро отправляет готовый кадр (одинаковый для UART, ESP-NOW и UDP);
// приём — либо побайтовый фид (UART: Router::on_bytes), либо покадровый
// (ESP-NOW/UDP: Router::on_frame).
//
// Контракт: transmit() получает буфер, действительный только на время вызова
// (транспорт копирует кадр сам, например в DMA-буфер или радио-пакет).

#include "core/net/net_types.hpp"

namespace blimp::net {

class Transport {
public:
    // Отправка готового кадра (11 + len + 2 байта). false — транспорт занят
    // или не может принять кадр (роутер засчитает tx_errors и повторит позже).
    virtual bool transmit(const uint8_t *frame, size_t len) = 0;

protected:
    // Полиморфное удаление не поддерживается (транспорты живут как стековые
    // объекты владельца) — RTTI/исключения в прошивке выключены.
    ~Transport() = default;
};

}  // namespace blimp::net
