// UART поверх STM32 HAL: прерывания + кольцевые буферы. См. uart_stm32.hpp.

#include "drivers/uart_stm32.hpp"

namespace {

// Реестр экземпляров: колбэки/прерывания HAL приходят по huart/USART-блоку.
constexpr size_t kMaxInstances = 8;
blimp::drivers::Stm32Uart *g_instances[kMaxInstances] = {};
size_t g_instance_count = 0;

blimp::drivers::Stm32Uart *find_instance(USART_TypeDef *uart)
{
    for (size_t i = 0; i < g_instance_count; ++i) {
        if (g_instances[i]->uart() == uart) {
            return g_instances[i];
        }
    }
    return nullptr;
}

// Тактирование UART-блока (пины — в board/).
void uart_clock_enable(USART_TypeDef *uart)
{
    if (uart == USART1) {
        __HAL_RCC_USART1_CLK_ENABLE();
    } else if (uart == USART2) {
        __HAL_RCC_USART2_CLK_ENABLE();
    } else if (uart == USART3) {
        __HAL_RCC_USART3_CLK_ENABLE();
    } else if (uart == UART4) {
        __HAL_RCC_UART4_CLK_ENABLE();
    } else if (uart == UART5) {
        __HAL_RCC_UART5_CLK_ENABLE();
    } else if (uart == USART6) {
        __HAL_RCC_USART6_CLK_ENABLE();
    } else if (uart == UART7) {
        __HAL_RCC_UART7_CLK_ENABLE();
    } else if (uart == UART8) {
        __HAL_RCC_UART8_CLK_ENABLE();
    }
}

// Номер прерывания UART-блока (неизвестный блок не поддерживается).
IRQn_Type uart_irqn(USART_TypeDef *uart)
{
    if (uart == USART1) {
        return USART1_IRQn;
    }
    if (uart == USART2) {
        return USART2_IRQn;
    }
    if (uart == USART3) {
        return USART3_IRQn;
    }
    if (uart == UART4) {
        return UART4_IRQn;
    }
    if (uart == UART5) {
        return UART5_IRQn;
    }
    if (uart == USART6) {
        return USART6_IRQn;
    }
    if (uart == UART7) {
        return UART7_IRQn;
    }
    return UART8_IRQn;
}

}  // namespace

namespace blimp::drivers {

Stm32Uart::Stm32Uart(USART_TypeDef *uart, uint32_t baud) : uart_(uart), baud_(baud)
{
    if (g_instance_count < kMaxInstances) {
        g_instances[g_instance_count++] = this;
    }
}

bool Stm32Uart::init()
{
    if (find_instance(uart_) != this) {
        return false;  // реестр переполнен
    }

    uart_clock_enable(uart_);
    huart_.Instance = uart_;
    huart_.Init.BaudRate = baud_;
    huart_.Init.WordLength = UART_WORDLENGTH_8B;
    huart_.Init.StopBits = UART_STOPBITS_1;
    huart_.Init.Parity = UART_PARITY_NONE;
    huart_.Init.Mode = UART_MODE_TX_RX;
    huart_.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart_.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart_) != HAL_OK) {
        return false;
    }

    const IRQn_Type irqn = uart_irqn(uart_);
    HAL_NVIC_SetPriority(irqn, 6, 0);
    HAL_NVIC_EnableIRQ(irqn);

    return HAL_UART_Receive_IT(&huart_, &rx_byte_, 1) == HAL_OK;
}

size_t Stm32Uart::write(const uint8_t *data, size_t len)
{
    if (data == nullptr || len == 0) {
        return 0;
    }
    const uint16_t used = static_cast<uint16_t>(tx_tail_ - tx_head_);
    const size_t free = kTxRingSize - used;
    if (len > free) {
        len = free;
    }
    for (size_t i = 0; i < len; ++i) {
        tx_ring_[static_cast<uint16_t>(tx_tail_ + i) & (kTxRingSize - 1)] = data[i];
    }
    tx_tail_ = static_cast<uint16_t>(tx_tail_ + len);

    __disable_irq();
    start_tx_locked();
    __enable_irq();
    return len;
}

size_t Stm32Uart::read(uint8_t *out, size_t cap)
{
    if (out == nullptr || cap == 0) {
        return 0;
    }
    const uint16_t used = static_cast<uint16_t>(rx_tail_ - rx_head_);
    size_t n = used;
    if (n > cap) {
        n = cap;
    }
    for (size_t i = 0; i < n; ++i) {
        out[i] = rx_ring_[static_cast<uint16_t>(rx_head_ + i) & (kRxRingSize - 1)];
    }
    rx_head_ = static_cast<uint16_t>(rx_head_ + n);
    return n;
}

void Stm32Uart::start_tx_locked()
{
    if (tx_busy_) {
        return;
    }
    const uint16_t used = static_cast<uint16_t>(tx_tail_ - tx_head_);
    if (used == 0) {
        return;
    }
    // Кусок до конца кольца (буфер передачи должен быть линейным).
    size_t chunk = kTxRingSize - (tx_head_ & (kTxRingSize - 1));
    if (chunk > used) {
        chunk = used;
    }
    tx_pending_ = static_cast<uint16_t>(chunk);
    tx_busy_ = true;
    if (HAL_UART_Transmit_IT(&huart_, const_cast<uint8_t *>(&tx_ring_[tx_head_ & (kTxRingSize - 1)]),
                             static_cast<uint16_t>(chunk)) != HAL_OK) {
        tx_busy_ = false;
        tx_pending_ = 0;
    }
}

void Stm32Uart::on_rx_byte()
{
    const uint16_t used = static_cast<uint16_t>(rx_tail_ - rx_head_);
    if (used >= kRxRingSize) {
        rx_dropped_ = rx_dropped_ + 1;  // кольцо полно — байт потерян
    } else {
        rx_ring_[rx_tail_ & (kRxRingSize - 1)] = rx_byte_;
        rx_tail_ = static_cast<uint16_t>(rx_tail_ + 1);
    }
    // Перезапуск приёма (состояние READY уже после завершения).
    HAL_UART_Receive_IT(&huart_, &rx_byte_, 1);
}

void Stm32Uart::on_tx_complete()
{
    tx_head_ = static_cast<uint16_t>(tx_head_ + tx_pending_);
    tx_pending_ = 0;
    tx_busy_ = false;
    start_tx_locked();  // контекст ISR — main не работает параллельно
}

void Stm32Uart::on_error()
{
    // Ошибка (overrun и т.п.) — HAL прервал приём; перезапускаем.
    if (huart_.RxState == HAL_UART_STATE_READY) {
        HAL_UART_Receive_IT(&huart_, &rx_byte_, 1);
    }
}

}  // namespace blimp::drivers

extern "C" {

void blimp_uart_irq(USART_TypeDef *uart)
{
    if (auto *inst = find_instance(uart)) {
        HAL_UART_IRQHandler(&inst->handle());
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (auto *inst = find_instance(huart->Instance)) {
        inst->on_rx_byte();
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (auto *inst = find_instance(huart->Instance)) {
        inst->on_tx_complete();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (auto *inst = find_instance(huart->Instance)) {
        inst->on_error();
    }
}

}  // extern "C"
