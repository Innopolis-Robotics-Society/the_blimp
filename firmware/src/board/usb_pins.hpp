#pragma once

// Пины USB OTG FS Mamba F722 APP (модуль board-слоя): DM/DP для USB CDC.
// Тактирование и периферия USB — в драйвере usb_cdc_stm32.

#include <cstdint>
#include <stm32f7xx_hal.h>

namespace blimp::board {

// Пины USB OTG FS: DM/DP в AF, БЕЗ подтяжек — как в эталонном примере
// STM32CubeF7 CDC (usbd_conf.c: GPIO_NOPULL): подтяжку D+ при подключении
// делает сама USB PHY, GPIO_PULLUP здесь только мешает шине.
void usb_pins_init(GPIO_TypeDef *dm_port, uint16_t dm_pin, GPIO_TypeDef *dp_port,
                   uint16_t dp_pin, uint8_t af);

}  // namespace blimp::board
