#pragma once

// Модель АКБ сима: напряжение под нагрузкой (просадка от тяги) и разряд.
// См. backlog/software-plan.md §3.2.
//
// Нагрузка задаётся командами тяги моторов ([-1, 1], как MotorCommands из
// sim/physics): ток = idle_current + max_current * среднее |команда|.
// Напряжение: V = ЭДС(soc) - ток * внутреннее сопротивление (просадка под
// нагрузкой); ЭДС линейна от emf_empty_v (soc = 0) до emf_full_v (soc = 1).
// Разряд: заряд уменьшается на ток * dt (monotone), soc ограничивается [0, 1].
//
// Детерминированно, без ГПСЧ и wall-clock. Единицы СИ.

namespace blimp::sim {

struct BatteryModelParams {
    double emf_full_v = 16.8;        // ЭДС при полном заряде (4S)
    double emf_empty_v = 13.2;       // ЭДС при пустом
    double internal_resistance_ohm = 0.08;  // внутреннее сопротивление
    double capacity_as = 7920.0;     // ёмкость, А*с (2.2 А*ч)
    double idle_current_a = 0.3;     // собственный расход (авионика)
    double max_current_a = 20.0;     // ток при полной тяге всех моторов
};

class BatteryModel {
public:
    explicit BatteryModel(const BatteryModelParams &p = BatteryModelParams{});

    // Команды тяги моторов [-1, 1] (по модулю — нагрузка). До update().
    void set_thrust(const float cmd[4]);

    // Тик модели: интегрирует разряд. true — заряд ещё есть (soc > 0).
    bool update(double dt_s);

    double voltage_v() const;    // напряжение под текущей нагрузкой
    double open_circuit_v() const;  // ЭДС без нагрузки (только soc)
    double current_a() const;    // текущий ток разряда
    double soc() const;          // остаток заряда, 0..1 (монотонно убывает)
    bool empty() const { return charge_as_ <= 0.0; }

    double sim_time_s() const { return time_s_; }

private:
    BatteryModelParams params_;
    double charge_as_ = 0.0;  // оставшийся заряд, А*с
    double current_a_ = 0.0;  // ток по последнему set_thrust
    double load_ = 0.0;       // средняя |команда| тяги, 0..1
    double time_s_ = 0.0;
};

}  // namespace blimp::sim
