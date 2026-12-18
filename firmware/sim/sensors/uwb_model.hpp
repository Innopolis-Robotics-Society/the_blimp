#pragma once

#include "core/estimator/estimator.hpp"
#include "rng.hpp"

#include <cstddef>
#include <cstdint>

// Модель UWB сима: шум позиции, пропадания фикса (dropouts), задержка доставки
// измерения (кольцевой буфер задержки). См. backlog/software-plan.md §3.2.
//
// Истина (настоящая позиция) подаётся через set_truth(); на каждом «измерении»
// (rate_hz) снимается снимок позиции и уходит в буфер задержки. Через delay_s
// снимок доставляется: к нему добавляется гауссов шум, а с вероятностью
// dropout_probability фикс считается пропавшим (sample.valid == false —
// «фикса нет»). Выход — estimator::UwbSample (формат бортового потребителя).
//
// Детерминированно: ГПСЧ только с явным seed, без wall-clock. Единицы СИ.
// Ограничение: на один вызов update() — не более одного измерения
// (dt не должен превышать 1 / rate_hz); ёмкость буфера задержки —
// kDelayBufferLen измерений (при переполнении самое старое выбрасывается).

namespace blimp::sim {

// Истинная позиция борта в локальных координатах зала (метры).
struct UwbTruth {
    double x_m = 0.0;
    double y_m = 0.0;
    double z_m = 0.0;
};

struct UwbModelParams {
    uint64_t seed = 1;

    double rate_hz = 20.0;  // частота измерений

    // Шум позиции (белый гауссов), СКО по осям, м.
    double noise_std_m[3] = {0.0, 0.0, 0.0};

    // Вероятность пропадания фикса на одно измерение (0..1).
    double dropout_probability = 0.0;

    // Задержка доставки измерения от момента съёмки, с.
    double delay_s = 0.0;
};

class UwbModel {
public:
    explicit UwbModel(const UwbModelParams &p = UwbModelParams{});

    // Истинная позиция на текущий момент сима (до update()).
    void set_truth(const UwbTruth &t) { truth_ = t; }

    // Тик модели: снимает измерения по расписанию, доставляет созревшие.
    // true — доставлено новое измерение (см. sample(), в т.ч. valid == false).
    bool update(double dt_s);

    const estimator::UwbSample &sample() const { return sample_; }

    double sim_time_s() const { return time_s_; }

    // Сколько измерений сейчас в буфере задержки (ожидают доставки).
    size_t pending() const { return count_; }

private:
    // Снимок измерения в буфере задержки.
    struct Slot {
        double t_meas_s = 0.0;     // момент съёмки
        double t_release_s = 0.0;  // момент доставки (t_meas + delay)
        double x_m = 0.0, y_m = 0.0, z_m = 0.0;
    };

    static constexpr size_t kDelayBufferLen = 256;

    UwbModelParams params_;
    Rng rng_;
    UwbTruth truth_;
    estimator::UwbSample sample_;
    double time_s_ = 0.0;
    uint64_t meas_index_ = 0;  // сколько измерений снято (для расписания)

    Slot buf_[kDelayBufferLen];
    size_t head_ = 0;  // самое старое измерение
    size_t count_ = 0;

    void push(const Slot &s);
    bool pop_due(Slot *out);
};

}  // namespace blimp::sim
