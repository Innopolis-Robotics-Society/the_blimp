#include "battery_model.hpp"

namespace blimp::sim {

BatteryModel::BatteryModel(const BatteryModelParams &p)
    : params_(p), charge_as_(p.capacity_as > 0.0 ? p.capacity_as : 0.0)
{
    current_a_ = params_.idle_current_a;
}

void BatteryModel::set_thrust(const float cmd[4])
{
    // Нагрузка — среднее по моторам |команда| (0..1); ток линеен от неё.
    double sum = 0.0;
    for (int i = 0; i < 4; ++i) {
        double c = static_cast<double>(cmd[i]);
        c = c < 0.0 ? -c : c;  // |команда|
        sum += c > 1.0 ? 1.0 : c;
    }
    load_ = sum / 4.0;
    current_a_ = params_.idle_current_a + params_.max_current_a * load_;
}

bool BatteryModel::update(double dt_s)
{
    if (!(dt_s > 0.0)) {
        return false;
    }
    time_s_ += dt_s;

    // Разряд: заряд монотонно убывает на ток * dt, не ниже нуля.
    charge_as_ -= current_a_ * dt_s;
    if (charge_as_ < 0.0) {
        charge_as_ = 0.0;
    }
    return charge_as_ > 0.0;
}

double BatteryModel::open_circuit_v() const
{
    const double soc01 = soc();
    return params_.emf_empty_v + (params_.emf_full_v - params_.emf_empty_v) * soc01;
}

double BatteryModel::voltage_v() const
{
    const double v = open_circuit_v() - current_a_ * params_.internal_resistance_ohm;
    return v > 0.0 ? v : 0.0;
}

double BatteryModel::current_a() const
{
    return current_a_;
}

double BatteryModel::soc() const
{
    return params_.capacity_as > 0.0 ? charge_as_ / params_.capacity_as : 0.0;
}

}  // namespace blimp::sim
