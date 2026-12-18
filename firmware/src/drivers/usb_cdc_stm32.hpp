#pragma once

// USB CDC ACM (Virtual COM Port) поверх USB OTG FS + HAL PCD (STM32F722).
//
// Плата всегда видна на PC как COM-порт (VID/PID — BLIMP_USB_VID/PID из
// blimp_config.h): через него идёт тот же MAVLink-поток, что и в радио, —
// телеметрия, диагностика (STATUSTEXT), команды (в т.ч. reboot в DFU).
//
// Стек минимальный и свой (CDC ACM 1.1, device/config/string-дескрипторы,
// control-конечная точка, bulk IN/OUT + interrupt IN для уведомлений) поверх
// HAL-драйвера PCD (stm32f7xx_hal_pcd.c). Без динамической памяти.
//
// Обработчик OTG_FS_IRQHandler (blimp_usb_irq) вызывается из
// src/board/stm32f7xx_it.c. Тактирование/пины — board/ + init().

#include "drivers/interfaces.hpp"

#include <stm32f7xx_hal.h>

namespace blimp::drivers {

class UsbCdc final : public UartStream {
public:
    // Кольцевые буферы: степень двойки.
    static constexpr size_t kRxRingSize = 512;
    static constexpr size_t kTxRingSize = 512;

    UsbCdc() = default;

    // Поднимает USB-устройство (CDC ACM) и начинает переговоры с хостом.
    // false — USB не стартовал (никогда не фатально: работаем без USB).
    bool init();

    // Хост прислал SET_CONFIGURATION: порт готов принимать/отдавать данные.
    bool configured() const { return configured_; }

    // UartStream: write() копирует в TX-кольцо (реально уезжает bulk IN),
    // read() — из RX-кольца (bulk OUT).
    size_t write(const uint8_t *data, size_t len) override;
    size_t read(uint8_t *out, size_t cap) override;

    // Байты, потерянные при переполнении колец (диагностика).
    uint32_t rx_dropped() const { return rx_dropped_; }
    uint32_t tx_dropped() const { return tx_dropped_; }

    PCD_HandleTypeDef &handle() { return hpcd_; }

    // Хуки из PCD-колбэков (контекст прерывания, вызываются диспетчером ниже).
    void on_setup();
    void on_data_in(uint8_t epnum);
    void on_data_out(uint8_t epnum);
    void on_reset();

private:
    // Состояние control-транзакции EP0.
    enum class Ep0State : uint8_t { Idle, DataIn, DataOut, StatusIn, StatusOut };

    // Ответ на GET_DESCRIPTOR/GET_LINE_CODING и т.п.: копирует в ep0_buf_,
    // шлёт кусками по 64 байта (EP0 MPS), затем ждёт status stage.
    void ep0_start_in(const uint8_t *data, uint16_t total, uint16_t wlength);
    void ep0_in_next();
    // Принять данные control-записи (SET_LINE_CODING и т.п.).
    void ep0_start_out(uint16_t wlength);
    // Status stage: IN ZLP (нет данных / control-запись завершена).
    void ep0_status_in();
    // Stall EP0 на неподдержанные запросы.
    void ep0_stall();

    void handle_setup(const uint8_t req[8]);
    void set_configuration(uint8_t value);

    // Пуск следующего куска TX-кольца в bulk IN (с отключёнными прерываниями).
    void kick_tx_locked();

    PCD_HandleTypeDef hpcd_ = {};

    /* ==================== EP0 ==================== */
    Ep0State ep0_state_ = Ep0State::Idle;
    uint8_t ep0_buf_[256] = {};  // ответ control-запроса (дескрипторы и пр.)
    uint16_t ep0_len_ = 0;    // всего байт в ответе
    uint16_t ep0_pos_ = 0;    // сколько уже ушло
    // Последний control-запрос (для маршрутизации data/status stage).
    uint8_t ep0_req_type_ = 0;
    uint8_t ep0_req_ = 0;

    /* ==================== Конфигурация ==================== */
    volatile bool configured_ = false;
    uint8_t line_coding_[7] = {0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08};  // 115200 8N1
    volatile bool dtr_ = false;

    /* ==================== Кольца ==================== */
    // RX: пишет прерывание (tail), читает main (head).
    uint8_t rx_tmp_[64] = {};  // приёмный буфер одного bulk-пакета
    volatile uint16_t rx_head_ = 0;
    volatile uint16_t rx_tail_ = 0;
    volatile uint8_t rx_ring_[kRxRingSize] = {};
    volatile uint32_t rx_dropped_ = 0;

    // TX: пишет main (tail), читает прерывание (head).
    volatile uint16_t tx_head_ = 0;
    volatile uint16_t tx_tail_ = 0;
    volatile uint8_t tx_ring_[kTxRingSize] = {};
    uint8_t tx_tmp_[64] = {};  // кусок для одного bulk-пакета
    volatile uint16_t tx_pending_ = 0;  // байт в текущей передаче HAL
    volatile bool tx_busy_ = false;
    volatile uint32_t tx_dropped_ = 0;
};

}  // namespace blimp::drivers

extern "C" {

// Диспетчеризация прерывания USB OTG FS.
// Вызывается из OTG_FS_IRQHandler (src/board/stm32f7xx_it.c).
void blimp_usb_irq(void);

}  // extern "C"
