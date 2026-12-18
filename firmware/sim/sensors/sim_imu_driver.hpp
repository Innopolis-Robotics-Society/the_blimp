#pragma once

#include "drivers/interfaces.hpp"
#include "imu_model.hpp"

// Адаптер ImuModel к интерфейсу драйвера blimp::drivers::Imu: сим подменяет
// железо IMU тем же кодом ядра, что и на борту (контракт параллельной работы,
// см. docs/architecture.md). Интерфейс drivers/interfaces.hpp не менялся —
// адаптер живёт в sim/sensors.
//
// Использование в SITL: на каждом шаге сима step(truth, dt) с истинными
// значениями из физики; ядро забирает сэмплы sample() как с настоящего
// датчика (false — свежего сэмпла нет).

namespace blimp::sim {

class SimImu final : public drivers::Imu {
public:
    explicit SimImu(ImuModel &model) : model_(model) {}

    // Шаг сима: подать истинные значения и продвинуть модель.
    // true — модель выдала новый сэмпл (его заберёт sample()).
    bool step(const ImuTruth &truth, double dt_s)
    {
        model_.set_truth(truth);
        if (!model_.update(dt_s)) {
            return false;
        }
        fresh_ = true;
        return true;
    }

    // drivers::Imu: true — сэмпл скопирован (один раз на свежий сэмпл).
    bool sample(estimator::ImuSample &out) override
    {
        if (!fresh_) {
            return false;
        }
        out = model_.sample();
        fresh_ = false;
        return true;
    }

private:
    ImuModel &model_;
    bool fresh_ = false;
};

}  // namespace blimp::sim
