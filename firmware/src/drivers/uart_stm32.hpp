#pragma once

// UART поверх STM32 HAL (реализация drivers::UartStream, см. interfaces.hpp).
//
// Приём и передача — в прерываниях, кольцевые буферы фиксированного размера,
// без динамической памяти. Тактирование и пины настраиваются в board/ и
// blimp_config.h; драйвер поднимает только саму периферию UART.
//
// Обработчики прерываний (blimp_uart_irq) вызываются из src/board/stm32f7xx_it.c.

#include "drivers/interfaces.hpp"

#include <stm32f7xx_hal.h>

namespace blimp::drivers {

class Stm32Uart final : public UartStream {
public:
    // Кольцевые буферы: степень двойки (индексы — свободно бегущие uint16).
    static constexpr size_t kRxRingSize = 512;
    static constexpr size_t kTxRingSize = 512;

    // uart — регистровый блок (USART1, USART2, ...), baud — из blimp_config.h.
    Stm32Uart(USART_TypeDef *uart, uint32_t baud);

    // Настраивает периферию и запускает приём в прерывании.
    // false — ошибка HAL (не поместилось в драйвер-реестр и т.п.).
    bool init();

    // UartStream: write() копирует в TX-кольцо и возвращает число принятых
    // байт (реальная передача идёт прерыванием); read() — из RX-кольца.
    size_t write(const uint8_t *data, size_t len) override;
    size_t read(uint8_t *out, size_t cap) override;

    UART_HandleTypeDef &handle() { return huart_; }
    USART_TypeDef *uart() const { return uart_; }

    // Байты, потерянные при переполнении RX-кольца (диагностика).
    uint32_t rx_dropped() const { return rx_dropped_; }

    // Хуки из HAL-колбэков (контекст прерывания, вызываются диспетчером ниже).
    void on_rx_byte();
    void on_tx_complete();
    void on_error();

private:
    // Пуск передачи очередного куска TX-кольца. Вызывать с выключенными
    // прерываниями (между main и ISR возможна гонка за tx_busy_).
    void start_tx_locked();

    USART_TypeDef *uart_;
    uint32_t baud_;
    UART_HandleTypeDef huart_ = {};

    // RX: пишет прерывание (tail), читает main (head).
    uint8_t rx_byte_ = 0;  // приёмный буфер HAL (1 байт)
    volatile uint16_t rx_head_ = 0;
    volatile uint16_t rx_tail_ = 0;
    volatile uint8_t rx_ring_[kRxRingSize] = {};
    volatile uint32_t rx_dropped_ = 0;

    // TX: пишет main (tail), читает прерывание (head).
    volatile uint16_t tx_head_ = 0;
    volatile uint16_t tx_tail_ = 0;
    volatile uint8_t tx_ring_[kTxRingSize] = {};
    volatile uint16_t tx_pending_ = 0;  // байт в текущей передаче HAL
    volatile bool tx_busy_ = false;
};

}  // namespace blimp::drivers

extern "C" {

// Диспетчеризация прерывания UART по экземплярам драйвера.
// Вызывается из обработчиков USARTx_IRQHandler (src/board/stm32f7xx_it.c).
void blimp_uart_irq(USART_TypeDef *uart);

}  // extern "C"
