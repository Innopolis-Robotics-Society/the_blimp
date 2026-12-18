// ICM-42688-P (SPI1): см. заголовок. Регистры — по datasheet TDK + сверка с
// Betaflight accgyro_spi_icm426xx.c.

#include "drivers/imu_icm42688.hpp"

#include "blimp_config.h"

#include <cstring>

namespace {

// Регистры (Bank 0).
constexpr uint8_t kRegTempData1 = 0x1D;   // дальше подряд: TEMP(2) ACCEL(6) GYRO(6)
constexpr uint8_t kRegPwrMgmt0 = 0x4E;
constexpr uint8_t kRegGyroConfig0 = 0x4F;
constexpr uint8_t kRegAccelConfig0 = 0x50;
constexpr uint8_t kRegWhoAmI = 0x75;

constexpr uint8_t kWhoAmI = 0x47;  // ICM-42688-P

// PWR_MGMT0: режимы Low-Noise для акселя (биты 1:0) и гиро (биты 3:2).
constexpr uint8_t kPwrAllOff = 0x00;
constexpr uint8_t kPwrAccelLnGyroLn = (3U << 0) | (3U << 2);

// Масштабы при FS_SEL=0: гиро ±2000 dps, аксель ±16 g (2^15 LSB).
constexpr float kGyroRpsPerLsb = 2000.0f * 3.14159265358979323846f / 180.0f / 32768.0f;
constexpr float kAccelMps2PerLsb = 16.0f * 9.80665f / 32768.0f;

// ODR 1 кГц: код 6 (Betaflight odrLUT: 8K=3, 4K=4, 2K=5, 1K=6).
constexpr uint8_t kOdr1khz = 6U;

int16_t be16(const uint8_t *p)
{
    return static_cast<int16_t>(static_cast<uint16_t>((p[0] << 8) | p[1]));
}

}  // namespace

namespace blimp::drivers {

void Icm42688::cs(bool select)
{
    // CS программный: LOW — транзакция.
    HAL_GPIO_WritePin(BLIMP_IMU_SPI_CS_PORT, BLIMP_IMU_SPI_CS_PIN,
                      select ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void Icm42688::spi_config(uint32_t polarity, uint32_t phase)
{
    spi_.Instance = BLIMP_IMU_SPI;
    spi_.Init.Mode = SPI_MODE_MASTER;
    spi_.Init.Direction = SPI_DIRECTION_2LINES;
    spi_.Init.DataSize = SPI_DATASIZE_8BIT;
    spi_.Init.CLKPolarity = polarity;
    spi_.Init.CLKPhase = phase;
    spi_.Init.NSS = SPI_NSS_SOFT;
    spi_.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;  // APB2/16 = 6.75 МГц
    spi_.Init.FirstBit = SPI_FIRSTBIT_MSB;
    spi_.Init.TIMode = SPI_TIMODE_DISABLE;
    spi_.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    spi_.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    (void)HAL_SPI_Init(&spi_);
}

bool Icm42688::write_reg(uint8_t reg, uint8_t val)
{
    const uint8_t tx[2] = {reg, val};
    cs(true);
    const HAL_StatusTypeDef st = HAL_SPI_Transmit(&spi_, const_cast<uint8_t *>(tx), 2, 50);
    cs(false);
    return st == HAL_OK;
}

bool Icm42688::read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    // SPI-чтение: адрес с битом R/W=1, затем len байт-заглушек.
    uint8_t tx[15] = {};
    uint8_t rx[15] = {};
    if (len + 1U > sizeof(tx)) {
        return false;
    }
    tx[0] = static_cast<uint8_t>(reg | 0x80U);
    cs(true);
    const HAL_StatusTypeDef st =
        HAL_SPI_TransmitReceive(&spi_, tx, rx, static_cast<uint16_t>(len + 1U), 50);
    cs(false);
    if (st != HAL_OK) {
        return false;
    }
    std::memcpy(buf, &rx[1], len);
    return true;
}

uint8_t Icm42688::read_reg(uint8_t reg)
{
    uint8_t v = 0;
    (void)read_regs(reg, &v, 1);
    return v;
}

bool Icm42688::init()
{
    // Пины (SCK/MISO/MOSI AF + CS) уже настроены board::imu_spi_pins_init().
    cs(false);
    __HAL_RCC_SPI1_CLK_ENABLE();

    // Режим SPI — 3 (CPOL=1/CPHA=1) по datasheet; отдельные экземпляры/партии
    // отвечают в режиме 0 — определяем по WHO_AM_I.
    spi_config(SPI_POLARITY_HIGH, SPI_PHASE_2EDGE);
    if (read_reg(kRegWhoAmI) != kWhoAmI) {
        spi_config(SPI_POLARITY_LOW, SPI_PHASE_1EDGE);
        if (read_reg(kRegWhoAmI) != kWhoAmI) {
            return false;
        }
    }

    // Последовательность — как в Betaflight icm426xxConfig: сначала всё
    // выключить, затем включить в Low-Noise (ODR/FSR настраиваются только
    // при включённых датчиках).
    (void)write_reg(kRegPwrMgmt0, kPwrAllOff);
    HAL_Delay(1);

    (void)write_reg(kRegPwrMgmt0, kPwrAccelLnGyroLn);
    HAL_Delay(1);

    // Масштабы/частота: FS_SEL=0 -> ±2000 dps / ±16 g, ODR 1 кГц.
    (void)write_reg(kRegGyroConfig0, kOdr1khz);
    HAL_Delay(15);  // время установления конфигурации (как в референсе)
    (void)write_reg(kRegAccelConfig0, kOdr1khz);
    HAL_Delay(15);

    ready_ = read_reg(kRegWhoAmI) == kWhoAmI;
    return ready_;
}

bool Icm42688::read(estimator::ImuSample &out)
{
    if (!ready_) {
        return false;
    }
    // Один burst: TEMP(2) + ACCEL_XYZ(6) + GYRO_XYZ(6), big-endian int16.
    uint8_t raw[14];
    if (!read_regs(kRegTempData1, raw, sizeof(raw))) {
        return false;
    }
    float acc[3] = {
        static_cast<float>(be16(&raw[2])) * kAccelMps2PerLsb,
        static_cast<float>(be16(&raw[4])) * kAccelMps2PerLsb,
        static_cast<float>(be16(&raw[6])) * kAccelMps2PerLsb,
    };
    float gyr[3] = {
        static_cast<float>(be16(&raw[8])) * kGyroRpsPerLsb,
        static_cast<float>(be16(&raw[10])) * kGyroRpsPerLsb,
        static_cast<float>(be16(&raw[12])) * kGyroRpsPerLsb,
    };

    // Ориентация датчика на плате (Betaflight alignSensors, CW270: x=-y, y=x).
#if BLIMP_IMU_ALIGN_CW_DEG == 270
    const float ax = -acc[1], ay = acc[0], az = acc[2];
    const float gx = -gyr[1], gy = gyr[0], gz = gyr[2];
#elif BLIMP_IMU_ALIGN_CW_DEG == 90
    const float ax = acc[1], ay = -acc[0], az = acc[2];
    const float gx = gyr[1], gy = -gyr[0], gz = gyr[2];
#elif BLIMP_IMU_ALIGN_CW_DEG == 180
    const float ax = -acc[0], ay = -acc[1], az = acc[2];
    const float gx = -gyr[0], gy = -gyr[1], gz = gyr[2];
#else
    const float ax = acc[0], ay = acc[1], az = acc[2];
    const float gx = gyr[0], gy = gyr[1], gz = gyr[2];
#endif

    out.accel_mps2[0] = ax;
    out.accel_mps2[1] = ay;
    out.accel_mps2[2] = az;
    out.gyro_rps[0] = gx;
    out.gyro_rps[1] = gy;
    out.gyro_rps[2] = gz;
    out.t_us = HAL_GetTick() * 1000U;
    return true;
}

}  // namespace blimp::drivers
