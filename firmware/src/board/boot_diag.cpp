// Стартовая диагностика борта: карман аварий в scratch-секторе flash,
// аварийная индикация и обработчики fault-исключений. См. boot_diag.hpp.
//
// Раскладка кармана (60 байт, words[15], сектор 7 = 0x08060000, 128K —
// ПОСЛЕДНИЙ сектор флеша, ВНЕ образа прошивки (образ не должен заходить за
// 0x08060000 — это закрыто линкер-скриптом, см. stm32f722_flash.ld).
// Урок: карман жил в секторе 4 (0x08010000), куда протёк образ >64K —
// стирание кармана уничтожало хвост прошивки. Читается: boot_test.sh --fault):
//   [0] магия|kind (0xFFFFFFFF — без аварий); kind — см. board/diag_kind.h
//   [1] флаги источника сброса RCC->CSR (POR/BOR/PIN/SFT/IWDG/...)
//   [2] счётчик стартов в сессии питания
//   [3] последняя стадия (diag_stage)
//   [4..7] CFSR / HFSR / BFAR / MMFAR
//   [8..12] диагностика USB прошлого запуска (board.hpp, g_usb_diag)
//   [13] PC виновной инструкции (из стека исключения; сверить с blimp_fc.map)
//   [14] LR из кадра исключения (цепочка вызовов)

#include "board/boot_diag.hpp"

#include "board/board.hpp"
#include "board/diag_kind.h"

#include <stm32f7xx_hal.h>

namespace {

// Диагностика аварий/зависаний (см. boot_diagnostics_check): причина
// аварийного старта и последняя стадия выполнения переживают NVIC_SystemReset.
__attribute__((section(".noinit"))) volatile uint32_t g_diag_boot;
__attribute__((section(".noinit"))) volatile uint32_t g_diag_stage;
__attribute__((section(".noinit"))) volatile uint32_t g_diag_count;  // счётчик стартов
__attribute__((section(".noinit"))) volatile uint32_t g_diag_cfsr;   // регистры сбоя
__attribute__((section(".noinit"))) volatile uint32_t g_diag_hfsr;   // (заполняются
__attribute__((section(".noinit"))) volatile uint32_t g_diag_bfar;   // в обработчике,
__attribute__((section(".noinit"))) volatile uint32_t g_diag_mmfar;  // переживают сброс)
__attribute__((section(".noinit"))) volatile uint32_t g_diag_pc;     // PC виновника
__attribute__((section(".noinit"))) volatile uint32_t g_diag_lr;     // LR из кадра


constexpr uint32_t kDiagBootMagic = 0x44494100UL;  // "DIА" (мл. байт — под kind)

// Мигание LED0 (PC15, по Betaflight MAMBAF722_2022B) в Error_Handler:
// вечный цикл оставляем только когда ничего больше не работает, но хотя бы
// видимо, что МК жив и где-то упал (см. tools/bench.py / осциллограф/глаза).
void error_led_init()
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {};
    gpio.Pin = GPIO_PIN_15;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio);
}



// ---- Аварийный самодиагноз: агрегатная запись в scratch-сектор при старте.
// Сектор 4 (0x08010000, 64K) — ВНЕ образа прошивки (<64K); читается из DFU:
//   ./tools/boot_test.sh --fault
// Раскладка (56 байт):
//   [0] магия|kind (0xFFFFFFFF — без аварий); kind: 1..4 = класс fault,
//       0xF0 = ошибка тактирования, 0xFF = зависание (IWDG)
//   [1] флаги источника сброса RCC->CSR (POR/BOR/PIN/SFT/IWDG/...)
//   [2] счётчик стартов в сессии питания
//   [3] последняя стадия (diag_stage)
//   [4..7] CFSR / HFSR / BFAR / MMFAR
//   [8..12] диагностика USB прошлого запуска (см. board.hpp, g_usb_diag)
//   [13] PC виновной инструкции (из стека исключения; сверить с blimp_fc.map)
constexpr uint32_t kFaultScratchAddr = 0x08060000U;  // сектор 7 (хвост флеша)
constexpr uint32_t kFaultMagic = 0xFA017C00U;

void scratch_write(uint32_t kind, uint32_t reset_flags)
{
    volatile uint32_t *dst = reinterpret_cast<volatile uint32_t *>(kFaultScratchAddr);
    const uint32_t words[15] = {
        (kind == 0) ? 0xFFFFFFFFU : (kFaultMagic | kind),
        reset_flags,
        g_diag_count,
        g_diag_stage,
        g_diag_cfsr,
        g_diag_hfsr,
        g_diag_bfar,
        g_diag_mmfar,
        blimp::board::g_usb_diag[0],
        blimp::board::g_usb_diag[1],
        blimp::board::g_usb_diag[2],
        blimp::board::g_usb_diag[3],
        blimp::board::g_usb_diag[4],
        g_diag_pc,
        g_diag_lr,
    };

    // Флеш-операции — ТОЛЬКО через штатный HAL-драйвер (HAL_FLASH*): он
    // соблюдает требуемую последовательность стирания/программирования и
    // сам дожидается завершения. Сырые записи (наш прежний вариант) на
    // «грязных» стартах (Go из ROM-загрузчика) стабильно давали шинную
    // ошибку (IMPRECISERR -> HardFault).
    if (HAL_FLASH_Unlock() != HAL_OK) {
        return;
    }
    FLASH_EraseInitTypeDef er = {};
    er.TypeErase = FLASH_TYPEERASE_SECTORS;
    er.Sector = FLASH_SECTOR_7;
    er.NbSectors = 1;
    er.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    uint32_t sector_error = 0;
    if (HAL_FLASHEx_Erase(&er, &sector_error) != HAL_OK) {
        (void)HAL_FLASH_Lock();
        return;
    }
    for (size_t i = 0; i < sizeof(words) / sizeof(words[0]); ++i) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                              kFaultScratchAddr + 4U * i, words[i]) != HAL_OK) {
            break;
        }
        (void)dst;  // данные пишутся через HAL, указатель — для читателей
    }
    (void)HAL_FLASH_Lock();
}



}  // namespace

namespace blimp::board {

// Стартовая диагностика: если прошлый запуск упал (fault/ошибка тактирования —
// магия g_diag_boot) или завис (сброс по IWDG) — фиксируем причину в
// scratch-сектор flash. Возвращает true — нужен уход в DFU (вызывающий
// прыгает в ROM-bootloader): плата сама перечисляется как STM32 BOOTLOADER,
// а данные читаются dfu-util из 0x08010000 (см. tools/boot_test.sh).
// Морги перед уходом (LED active-low): 1..4 — класс fault, 6 — тактирование,
// 8 — зависание (IWDG).
bool boot_diagnostics_check()
{
    const uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;  // сброс флагов источника сброса

    // После включения питания .noinit — мусор: обнуляем диагностические
    // слова, чтобы карман не пугал случайными значениями (count/stage/регистры).
    if ((csr & RCC_CSR_PORRSTF) != 0U) {
        g_diag_boot = 0;
        g_diag_stage = 0;
        g_diag_count = 0;
        g_diag_cfsr = 0;
        g_diag_hfsr = 0;
        g_diag_bfar = 0;
        g_diag_mmfar = 0;
    }

    const bool wdg = (csr & RCC_CSR_IWDGRSTF) != 0U;
    const bool faulted = (g_diag_boot & 0xFFFFFF00U) == kDiagBootMagic;
    const uint32_t kind = faulted ? (g_diag_boot & 0xFFU) : (wdg ? BLIMP_FAULT_HANG : 0U);
    g_diag_boot = 0;
    g_diag_count = g_diag_count + 1U;

    // Пишем агрегат ВСЕГДА: след «счётчик стартов + источник сброса» — главный
    // свидетель петли перезапусков (сектор стирается целиком, поэтому регистры
    // сбоя берутся из .noinit, а не копируются из flash).
    scratch_write(kind, csr);

    if (kind == 0) {
        return false;  // обычный старт
    }

    error_led_init();
    const uint32_t blinks = (kind == BLIMP_FAULT_HANG) ? 8U
                          : (kind == BLIMP_FAULT_CLOCK) ? 6U : kind;
    const uint32_t phase = SystemCoreClock / 24U;  // ≈0.3 с фазы при любых тактах
    for (uint32_t k = 0; k < blinks; ++k) {
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_RESET);  // LED горит
        for (volatile uint32_t i = 0; i < phase;) {
            i = i + 1;
        }
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);
        for (volatile uint32_t i = 0; i < phase;) {
            i = i + 1;
        }
    }
    return true;  // вызывающий (board::init) уходит в DFU
}


}  // namespace blimp::board


namespace blimp::board {
// Диагностика USB-стека (раскладка — в board.hpp): пишет драйвер
// usb_cdc_stm32, копия уезжает в scratch-сектор при каждом старте.
__attribute__((section(".noinit"))) volatile uint32_t g_usb_diag[5];
}  // namespace blimp::board


namespace blimp::board {

// Маркер стадии выполнения (диагностика зависаний): пишется в .noinit,
// после сброса по IWDG попадает в scratch-сектор flash (см. boot_test.sh).
void diag_stage(uint32_t stage)
{
    g_diag_stage = stage;
}


}  // namespace blimp::board

extern "C" {

// Fault-обработчики (stm32f7xx_it.c): сохраняем регистры сбоя в scratch-сектор
// flash, помечаем аварийный старт в .noinit и СБРАСЫВАЕМ МК — выход в DFU
// делает boot_diagnostics_check() следующего старта (до включения IWDG:
// остановить его нельзя). Причина читается из 0x08010000 (см. fault_scratch_write).
// kind: 1=HardFault, 2=MemManage, 3=BusFault, 4=UsageFault.
extern "C" [[noreturn]] void blimp_fault(uint32_t kind, uint32_t stacked_pc,
                                         uint32_t stacked_lr)
{
    __disable_irq();
    // Регистры сбоя — в .noinit (переживают NVIC_SystemReset); в flash их
    // пишет boot_diagnostics_check() следующего старта.
    g_diag_cfsr = SCB->CFSR;
    g_diag_hfsr = SCB->HFSR;
    g_diag_bfar = SCB->BFAR;
    g_diag_mmfar = SCB->MMFAR;
    g_diag_pc = stacked_pc;  // PC виновной инструкции (из стека исключения)
    g_diag_lr = stacked_lr;  // LR — цепочка вызовов
    g_diag_boot = kDiagBootMagic | kind;
    __DSB();
    NVIC_SystemReset();
    while (true) {
    }
}

// Ошибки тактирования и прочие фатальные условия (не fault-исключения):
// тот же путь — метка в .noinit + сброс -> выход в DFU на следующем старте.
void Error_Handler()
{
    __disable_irq();
    g_diag_cfsr = 0;
    g_diag_hfsr = 0;
    g_diag_bfar = 0;
    g_diag_mmfar = 0;
    g_diag_boot = kDiagBootMagic | BLIMP_FAULT_CLOCK;
    __DSB();
    NVIC_SystemReset();
    while (true) {
    }
}

}  // extern "C"
