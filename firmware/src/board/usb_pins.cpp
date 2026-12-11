// Пины USB OTG FS Mamba F722 APP (модуль board-слоя). См. board/usb_pins.hpp.

#include "board/usb_pins.hpp"

#include "board/pins.hpp"

namespace blimp::board {

// Пины USB OTG FS: DM/DP в AF, БЕЗ подтяжек — как в эталонном примере
// STM32CubeF7 CDC (usbd_conf.c: GPIO_NOPULL): подтяжку D+ при подключении
// делает сама USB PHY, GPIO_PULLUP здесь только мешает шине.
void usb_pins_init(GPIO_TypeDef *dm_port, uint16_t dm_pin, GPIO_TypeDef *dp_port,
                   uint16_t dp_pin, uint8_t af)
{
    gpio_clock_enable(dm_port);
    gpio_clock_enable(dp_port);

    GPIO_InitTypeDef gpio = {};
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = af;

    gpio.Pin = dm_pin;
    HAL_GPIO_Init(dm_port, &gpio);
    gpio.Pin = dp_pin;
    HAL_GPIO_Init(dp_port, &gpio);
}

}  // namespace blimp::board
