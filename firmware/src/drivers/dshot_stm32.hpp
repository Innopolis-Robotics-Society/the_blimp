#pragma once

// DShot-вывод ×4: бит-бэнг по GPIO с таймингом по DWT cycle counter.
//
// Пины моторов — BLIMP_DSHOT_M1..M4 (blimp_config.h; конфигурируются
// board::dshot_pins_init()). Таймеры/DMA не используются: кадр каждого
// мотора генерируется последовательно на своём пине (16 бит, MSB-первый),
// прерывания закрываются только на время одного кадра (27..107 мкс в
// зависимости от BLIMP_DSHOT_RATE) — детерминированный тайминг без
// таблиц DMA-запросов. Кадры собирает core/motors (dshot_frame).
//
// Протокол DShot: бит-период T = 1/частота; «1» — импульс 0.75T, «0» —
// 0.375T; между кадрами — пауза сброса (>= 12 мкс, берём 20 мкс).

#include "core/motors/motor_output.hpp"

#include <cstdint>

namespace blimp::drivers {

class Stm32Dshot {
public:
    // Включает DWT cycle counter (тайминг); пины уже настроены board::init.
    bool init();

    // Шлёт кадры всем моторам (frames[i] — от motors::MotorOutput::frame()).
    void send(const uint16_t (&frames)[blimp::motors::kMotors]);

private:
    void send_frame(uint8_t motor, uint16_t frame);
    void delay_cycles(uint32_t cycles);

    bool ready_ = false;
};

}  // namespace blimp::drivers
