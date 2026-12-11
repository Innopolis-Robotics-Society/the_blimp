#pragma once

#include "core/estimator/estimator.hpp"
#include "rng.hpp"

#include <cstdint>

// Модель IMU сима: гиро/аксель — шум (детерминированный seed), смещение
// (константное + медленный дрейф), ограничение диапазонов.
// См. backlog/software-plan.md §3.2.
//
// Истина подаётся снаружи (из физики) через set_truth(), модель выдаёт
// сэмплы estimator::ImuSample (тот же формат, что drivers::Imu — модель
// подменяет железо через интерфейсы драйверов). Оси — как в estimator:
// x — вперёд, y — вправо, z — вниз; accel — удельная сила (с гравитацией).
//
// Детерминированно: ГПСЧ только с явным seed, без wall-clock. Единицы СИ.
// Ограничение: на один вызов update() выдаётся не более одного сэмпла —
// dt не должен превышать 1 / rate_hz.

namespace blimp::sim {

// Истинные значения, «видимые» датчиком на текущем шаге сима.
struct ImuTruth {
    double gyro_rps[3] = {0.0, 0.0, 0.0};    // угловая скорость, рад/с
    double accel_mps2[3] = {0.0, 0.0, 0.0};  // удельная сила, м/с² (с гравитацией)
};

struct ImuModelParams {
    uint64_t seed = 1;

    double rate_hz = 1000.0;  // частота выдачи сэмплов

    // Шум (белый гауссов), СКО на сэмпл.
    double gyro_noise_std_rps = 0.0;
    double accel_noise_std_mps2 = 0.0;

    // Константное смещение (bias), добавляется к истине.
    double gyro_bias_rps[3] = {0.0, 0.0, 0.0};
    double accel_bias_mps2[3] = {0.0, 0.0, 0.0};

    // Медленный дрейф смещения (случайное блуждание): приращение bias на
    // каждом update() равно drift_std * sqrt(dt) * N(0,1). 0 — дрейф выключен.
    double gyro_drift_std_rps = 0.0;
    double accel_drift_std_mps2 = 0.0;

    // Диапазоны измерения (±): выход ограничивается (насыщение). 0 — без
    // ограничения. Дефолты — как у ICM-42688 (±2000 град/с, ±16 g).
    double gyro_range_rps = 34.9066;   // 2000 град/с
    double accel_range_mps2 = 156.903;  // 16 g
};

class ImuModel {
public:
    explicit ImuModel(const ImuModelParams &p = ImuModelParams{});

    // Истинные значения на текущий момент сима (до update()).
    void set_truth(const ImuTruth &t) { truth_ = t; }

    // Тик модели: накапливает время, обновляет дрейф, при достижении периода
    // выдаёт сэмпл. true — новый сэмпл готов (см. sample()).
    bool update(double dt_s);

    const estimator::ImuSample &sample() const { return sample_; }

    // Текущее смещение (константа + дрейф), для сценариев и тестов.
    void gyro_bias(double out_rps[3]) const;
    void accel_bias(double out_mps2[3]) const;

    double sim_time_s() const { return time_s_; }

private:
    ImuModelParams params_;
    Rng rng_;
    ImuTruth truth_;
    estimator::ImuSample sample_;
    double time_s_ = 0.0;
    uint64_t sample_index_ = 0;  // сколько сэмплов выдано (для расписания)
    double gyro_bias_[3] = {0.0, 0.0, 0.0};
    double accel_bias_[3] = {0.0, 0.0, 0.0};
};

}  // namespace blimp::sim
