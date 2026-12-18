// Диагностический «мигающий»: минимальная проверка «код вообще выполняется».
// Никакого HAL/libc — только прямые регистры. Мигаем всеми кандидатами-пинами
// (слоты как в boot_stage_marker) + пищалка PB2. Если это не работает —
// проблема НЕ в нашей логике, а в прошивке/загрузке платы.

#include <cstdint>

#define RCC_AHB1ENR (*(volatile uint32_t *)0x40023830UL)
#define GPIOA_MODER (*(volatile uint32_t *)0x40020000UL)
#define GPIOB_MODER (*(volatile uint32_t *)0x40020400UL)
#define GPIOC_MODER (*(volatile uint32_t *)0x40020800UL)
#define GPIOA_BSRR  (*(volatile uint32_t *)0x40020018UL)
#define GPIOB_BSRR  (*(volatile uint32_t *)0x40020418UL)
#define GPIOC_BSRR  (*(volatile uint32_t *)0x40020818UL)

static void delay()
{
    for (volatile uint32_t i = 0; i < 4000000U;) {
        i = i + 1;
    }
}

struct Slot {
    volatile uint32_t *moder;
    volatile uint32_t *bsrr;
    uint32_t pin;
};

int main()
{
    RCC_AHB1ENR |= (1U << 0) | (1U << 1) | (1U << 2);  // GPIOA/B/C
    (void)RCC_AHB1ENR;

    const Slot slots[] = {
        {&GPIOC_MODER, &GPIOC_BSRR, 15},  // PC15
        {&GPIOC_MODER, &GPIOC_BSRR, 14},  // PC14
        {&GPIOC_MODER, &GPIOC_BSRR, 13},  // PC13
        {&GPIOB_MODER, &GPIOB_BSRR, 2},   // PB2 (площадки пищалки)
        {&GPIOB_MODER, &GPIOB_BSRR, 3},   // PB3
        {&GPIOA_MODER, &GPIOA_BSRR, 15},  // PA15
    };

    // все пины — выходы
    for (const Slot &s : slots) {
        *s.moder = (*s.moder & ~(3U << (s.pin * 2U))) | (1U << (s.pin * 2U));
    }

    // ВСЕ кандидаты синхронно шлют квадратную волну ~1 Гц:
    // тестером видно 1.65В среднего / 0↔3.3В скачки на ЛЮБОЙ площадке,
    // глазами — мигание любого светодиода.
    while (true) {
        for (const Slot &s : slots) {
            *s.bsrr = (1U << s.pin);
        }
        delay();
        for (const Slot &s : slots) {
            *s.bsrr = (1U << (s.pin + 16U));
        }
        delay();
    }
}
