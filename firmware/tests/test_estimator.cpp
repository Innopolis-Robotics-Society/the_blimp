#include "test_framework.hpp"

#include "core/estimator/estimator.hpp"

using blimp::estimator::Estimator;
using blimp::estimator::GyroBiasCalibrator;
using blimp::estimator::ImuSample;
using blimp::estimator::Params;
using blimp::estimator::State;
using blimp::estimator::UwbSample;

namespace {

constexpr float kG = 9.80665f;
constexpr float kPi = 3.14159265358979323846f;

// Детерминированный «шум» гиро для синтетики: LCG, значения в [-1, 1).
// Псевдошум вместо std::random — воспроизводимый тест без зависимостей.
struct Lcg {
    uint32_t state = 0x2545F491U;
    float next()
    {
        state = state * 1664525U + 1013904223U;
        return static_cast<float>(state >> 8) * (1.0f / 8388608.0f) - 1.0f;
    }
};

ImuSample make_imu(float gx, float gy, float gz, float ax = 0.0f, float ay = 0.0f, float az = 0.0f)
{
    ImuSample imu;
    imu.gyro_rps[0] = gx;
    imu.gyro_rps[1] = gy;
    imu.gyro_rps[2] = gz;
    imu.accel_mps2[0] = ax;
    imu.accel_mps2[1] = ay;
    imu.accel_mps2[2] = az;
    return imu;
}

UwbSample make_uwb(float x, float y, float z, uint16_t age_ms = 0, bool valid = true)
{
    UwbSample p;
    p.x_m = x;
    p.y_m = y;
    p.z_m = z;
    p.age_ms = age_ms;
    p.valid = valid;
    return p;
}

}  // namespace

// 1. Интегрирование без шума: постоянная угловая скорость -> точный угол.
//    Аксель нулевой: |a| далеко от g, гейт коррекции закрыт -> чистое
//    интегрирование гироскопа.
TEST(gyro_integration_constant_rate_exact)
{
    Estimator est;
    const float dt = 0.01f;
    const float wx = 0.2f, wy = -0.1f, wz = 0.3f;  // rad/s
    for (int i = 0; i < 100; ++i) {
        est.predict(make_imu(wx, wy, wz), dt);
    }
    const State &s = est.state();
    CHECK_NEAR(s.attitude.roll_rad, 0.2f, 1e-4);
    CHECK_NEAR(s.attitude.pitch_rad, -0.1f, 1e-4);
    CHECK_NEAR(s.attitude.yaw_rad, 0.3f, 1e-4);
}

// 2. Альфа-фильтр: ступенька в UWB-позиции -> монотонная сходимость,
//    стационарная ошибка нулевая.
TEST(uwb_alpha_filter_step_converges_monotonically)
{
    Estimator est;
    const float dt = 0.02f;

    // Разогрев на нуле (захват трека).
    for (int i = 0; i < 5; ++i) {
        est.update_uwb(make_uwb(0.0f, 0.0f, 0.0f), dt);
    }
    CHECK(est.state().uwb_valid);

    // Ступенька в измерении.
    const float target[3] = {2.0f, -1.0f, 0.5f};
    float prev_x = est.state().position_m[0];
    bool monotonic = true;
    for (int i = 0; i < 100; ++i) {
        est.update_uwb(make_uwb(target[0], target[1], target[2]), dt);
        const float x = est.state().position_m[0];
        if (x < prev_x - 1e-6f) {
            monotonic = false;
        }
        prev_x = x;
    }
    CHECK(monotonic);

    // Стационарная ошибка нулевая: после сходимости позиция == измерению.
    CHECK_NEAR(est.state().position_m[0], target[0], 1e-3);
    CHECK_NEAR(est.state().position_m[1], target[1], 1e-3);
    CHECK_NEAR(est.state().position_m[2], target[2], 1e-3);
}

// 3. Валидность: p.valid=false и устаревший age_ms -> uwb_valid сбрасывается.
TEST(uwb_validity_flag_resets)
{
    Estimator est;
    const float dt = 0.02f;

    // Валидный свежий сэмпл -> валидность поднята.
    est.update_uwb(make_uwb(1.0f, 2.0f, 3.0f), dt);
    CHECK(est.state().uwb_valid);

    // valid=false -> сброс.
    est.update_uwb(make_uwb(1.0f, 2.0f, 3.0f, 0, /*valid=*/false), dt);
    CHECK(!est.state().uwb_valid);

    // Снова поднимаем.
    est.update_uwb(make_uwb(1.0f, 2.0f, 3.0f), dt);
    CHECK(est.state().uwb_valid);

    // Свежесть: age_ms больше таймаута -> сброс, даже при valid=true.
    UwbSample stale = make_uwb(1.0f, 2.0f, 3.0f);
    stale.age_ms = static_cast<uint16_t>(est.params().uwb_timeout_ms + 100U);
    est.update_uwb(stale, dt);
    CHECK(!est.state().uwb_valid);

    // Таймаут без новых сэмплов: predict() накапливает паузу и сбрасывает
    // валидность, когда данных нет дольше uwb_timeout_ms.
    est.update_uwb(make_uwb(1.0f, 2.0f, 3.0f), dt);
    CHECK(est.state().uwb_valid);
    const ImuSample imu = make_imu(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, kG);
    for (int i = 0; i < 20; ++i) {  // 20 * 0.02 c = 0.4 c > 0.3 c таймаута
        est.predict(imu, dt);
    }
    CHECK(!est.state().uwb_valid);
}

// 4. Коррекция по акселям: статический сэмпл (0,0,g) с заваленным креном
//    -> roll стремится к нулю.
TEST(accel_correction_drives_roll_to_zero)
{
    Estimator est;
    // Заваливаем крен гироскопом (гейт акселя закрыт: |a| = 0 далеко от g).
    for (int i = 0; i < 50; ++i) {
        est.predict(make_imu(0.5f, 0.0f, 0.0f), 0.02f);
    }
    CHECK(est.state().attitude.roll_rad > 0.3f);

    // Статический сэмпл (0,0,g): гейт открыт, roll_acc = 0 -> крен затухает.
    float prev_roll = est.state().attitude.roll_rad;
    bool decreasing = true;
    for (int i = 0; i < 300; ++i) {
        est.predict(make_imu(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, kG), 0.02f);
        const float roll = est.state().attitude.roll_rad;
        if (roll > prev_roll + 1e-6f) {
            decreasing = false;
        }
        prev_roll = roll;
    }
    CHECK(decreasing);
    CHECK_NEAR(est.state().attitude.roll_rad, 0.0f, 1e-2);
    CHECK_NEAR(est.state().attitude.pitch_rad, 0.0f, 1e-3);
}

// 5. Скорость: движение позиции линейно -> оценка скорости приближается
//    к истинной.
TEST(velocity_estimate_converges_to_true)
{
    Estimator est;
    const float dt = 0.02f;
    const float v_true[3] = {0.5f, -0.3f, 0.1f};

    for (int i = 0; i < 300; ++i) {
        const float t = static_cast<float>(i) * dt;
        est.update_uwb(make_uwb(v_true[0] * t, v_true[1] * t, v_true[2] * t), dt);
    }
    CHECK(est.state().uwb_valid);
    for (int i = 0; i < 3; ++i) {
        CHECK_NEAR(est.state().velocity_mps[i], v_true[i], 2e-2);
    }
    // Позиция не разъезжается с истинной (с учётом запаздывания фильтра).
    const float t_end = 299.0f * dt;
    for (int i = 0; i < 3; ++i) {
        CHECK_NEAR(est.state().position_m[i], v_true[i] * t_end, 0.15);
    }
}

TEST(gyro_bias_calibrator_averages_static_sample)
{
    blimp::estimator::GyroBiasCalibrator cal;
    blimp::estimator::ImuSample imu;
    imu.gyro_rps[0] = 0.008f;
    imu.gyro_rps[1] = -0.004f;
    imu.gyro_rps[2] = 0.012f;
    imu.accel_mps2[2] = 9.80665f;  // стоит на месте

    bool done = false;
    for (int i = 0; i < 250; ++i) {  // 2.5 с по 10 мс
        done = cal.feed(imu, 0.01f);
    }
    CHECK(done);
    CHECK(cal.ready());
    CHECK_NEAR(cal.bias_rps()[0], 0.008f, 1e-5);
    CHECK_NEAR(cal.bias_rps()[1], -0.004f, 1e-5);
    CHECK_NEAR(cal.bias_rps()[2], 0.012f, 1e-5);

    cal.apply(imu);
    CHECK_NEAR(imu.gyro_rps[0], 0.0f, 1e-5);
    CHECK_NEAR(imu.gyro_rps[2], 0.0f, 1e-5);
}

TEST(gyro_bias_calibrator_restarts_window_on_motion)
{
    blimp::estimator::GyroBiasCalibrator cal;
    blimp::estimator::ImuSample imu;
    imu.accel_mps2[2] = 9.80665f;

    // 1.9 с неподвижно — почти готово.
    imu.gyro_rps[2] = 0.01f;
    for (int i = 0; i < 190; ++i) {
        CHECK(!cal.feed(imu, 0.01f));
    }
    // Движение — окно сбрасывается.
    imu.gyro_rps[2] = 1.0f;
    CHECK(!cal.feed(imu, 0.01f));
    imu.gyro_rps[2] = 0.01f;
    for (int i = 0; i < 100; ++i) {  // 1.0 с — ещё не окно
        CHECK(!cal.feed(imu, 0.01f));
    }
    for (int i = 0; i < 110; ++i) {  // +1.1 с — окно прошло (с запасом на float)
        (void)cal.feed(imu, 0.01f);
    }
    CHECK(cal.ready());
}

TEST(gyro_bias_calibrator_requires_level_accel)
{
    blimp::estimator::GyroBiasCalibrator cal;
    blimp::estimator::ImuSample imu;
    imu.accel_mps2[2] = 2.0f * 9.80665f;  // перегрузка/манёвр — не калибруем
    for (int i = 0; i < 300; ++i) {
        CHECK(!cal.feed(imu, 0.01f));
    }
    CHECK(!cal.ready());
}

// Ключевой сценарий issue #13: синтетика со смещением гиро ~0.5 °/s и шумом.
// До калибровки интегрированный yaw дрейфует на полный угол смещения; после
// авто-калибровки на старте (борт стоит) дрейф заметно ниже.
TEST(gyro_bias_calibration_reduces_yaw_drift)
{
    const float bias_z = 0.5f * kPi / 180.0f;  // «измеренные» 0.5 °/s в рад/с
    const float noise_amp = 0.005f;            // рад/с — шум гиро (с запасом)
    const float dt = 0.01f;                    // 100 Гц
    const int kTicks = 6000;                   // 60 с статики

    // «До»: чистое интегрирование гиро со смещением — yaw без калибровки.
    Estimator est_before;
    Lcg rng_before;
    for (int i = 0; i < kTicks; ++i) {
        ImuSample imu;
        imu.gyro_rps[2] = bias_z + noise_amp * rng_before.next();
        est_before.predict(imu, dt);
    }
    const float drift_before = est_before.state().attitude.yaw_rad;

    // «После»: 2 с неподвижности на старте — калибровка, дальше вычитание
    // bias (как в main.cpp: feed -> apply -> predict на каждом тике).
    Estimator est_after;
    GyroBiasCalibrator cal;
    Lcg rng_after;
    for (int i = 0; i < kTicks; ++i) {
        ImuSample imu;
        imu.gyro_rps[2] = bias_z + noise_amp * rng_after.next();
        imu.accel_mps2[2] = kG;  // борт стоит
        (void)cal.feed(imu, dt);
        cal.apply(imu);
        est_after.predict(imu, dt);
    }
    const float drift_after = est_after.state().attitude.yaw_rad;

    CHECK(cal.ready());
    // Явные значения до/после: «до» — дрейф смещения за 60 с (~0.52 рад ≈ 30°),
    // «после» — остаток (окно калибровки + ошибка оценки bias).
    CHECK_NEAR(drift_before, bias_z * 60.0f, 0.05);
    CHECK_NEAR(drift_after, 0.0f, 0.06);
    // «Заметно ниже» — минимум в 5 раз.
    CHECK(drift_after < 0.2f * drift_before);
}

// Шум: усреднение по окну оценивает bias с ошибкой ~σ/sqrt(N) — шум не
// «просачивается» в оценку смещения.
TEST(gyro_bias_calibrator_averages_out_noise)
{
    GyroBiasCalibrator cal;
    const float bias[3] = {0.008f, -0.004f, 0.012f};
    const float noise_amp = 0.01f;  // амплитуда шума больше смещения
    Lcg rng;
    ImuSample imu;
    imu.accel_mps2[2] = kG;  // борт стоит
    bool done = false;
    for (int i = 0; i < 250 && !done; ++i) {
        for (int a = 0; a < 3; ++a) {
            imu.gyro_rps[a] = bias[a] + noise_amp * rng.next();
        }
        done = cal.feed(imu, 0.01f);
    }
    CHECK(done);
    // Допуск: амплитуда шума / sqrt(N) с большим запасом (детерминированный
    // сигнал — не подгонка под одну реализацию).
    for (int a = 0; a < 3; ++a) {
        CHECK_NEAR(cal.bias_rps()[a], bias[a], 0.003);
    }
}

// Короткое окно: неподвижность короче окна калибровки — bias не готов,
// ничего не вычитаем (apply — no-op до готовности).
TEST(gyro_bias_calibrator_short_window_gives_no_calibration)
{
    GyroBiasCalibrator cal;
    ImuSample imu;
    imu.gyro_rps[0] = 0.008f;
    imu.gyro_rps[2] = 0.012f;
    imu.accel_mps2[2] = kG;  // борт стоит
    for (int i = 0; i < 100; ++i) {  // 1.0 с — короче окна (2 с)
        CHECK(!cal.feed(imu, 0.01f));
    }
    CHECK(!cal.ready());
    ImuSample probe = imu;
    cal.apply(probe);
    CHECK_NEAR(probe.gyro_rps[0], imu.gyro_rps[0], 0.0);  // вычитания нет
    CHECK_NEAR(probe.gyro_rps[2], imu.gyro_rps[2], 0.0);

    // Дальше борт едет: окно сбрасывается, калибровка не завершается вовсе.
    ImuSample moving = imu;
    moving.gyro_rps[2] = 1.0f;
    for (int i = 0; i < 200; ++i) {
        CHECK(!cal.feed(moving, 0.01f));
    }
    CHECK(!cal.ready());
}

int main()
{
    return testfw::run_all();
}
