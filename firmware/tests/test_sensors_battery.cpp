// Тесты свойств модели АКБ сима (software-plan.md §3.2): ток от тяги,
// просадка напряжения под нагрузкой, монотонный разряд, отсутствие разряда
// без нагрузки, ограничение по пустому заряду.
//
// Модель компилируется в этот translation unit напрямую: по AGENTS.md в
// tests/CMakeLists.txt допустима лишь одна строка регистрации теста, поэтому
// implementation-файл подключается здесь (образец — test_physics.cpp).

#include "../sim/sensors/battery_model.hpp"
#include "../sim/sensors/battery_model.cpp"

#include "test_framework.hpp"

namespace {

using blimp::sim::BatteryModel;
using blimp::sim::BatteryModelParams;

constexpr double kDt = 0.01;  // фиксированный шаг, 10 мс

// Явные параметры: линейная ЭДС 12..16 В, сопротивление 0.1 Ом, большая
// ёмкость (на прогонах разряд слабый), ток 0.5 А (авионика) + 10 А (тяга).
BatteryModelParams test_params(double capacity_as = 1e6)
{
    BatteryModelParams p;
    p.emf_full_v = 16.0;
    p.emf_empty_v = 12.0;
    p.internal_resistance_ohm = 0.1;
    p.capacity_as = capacity_as;
    p.idle_current_a = 0.5;
    p.max_current_a = 10.0;
    return p;
}

}  // namespace

// 1. Ток от тяги: ток = idle + max * среднее |команда| (с насыщением команд).
TEST(battery_current_follows_thrust)
{
    BatteryModel m(test_params());

    const float full[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    m.set_thrust(full);
    CHECK_NEAR(m.current_a(), 10.5, 1e-9);  // 0.5 + 10 * 1

    const float none[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    m.set_thrust(none);
    CHECK_NEAR(m.current_a(), 0.5, 1e-9);  // только авионика

    const float half[4] = {-1.0f, -1.0f, 0.0f, 0.0f};  // |команда|: тяга по модулю
    m.set_thrust(half);
    CHECK_NEAR(m.current_a(), 5.5, 1e-9);  // 0.5 + 10 * 0.5

    const float over[4] = {2.0f, 0.0f, 0.0f, 0.0f};  // команда ограничена 1
    m.set_thrust(over);
    CHECK_NEAR(m.current_a(), 3.0, 1e-9);  // 0.5 + 10 * 0.25
}

// 2. Просадка под нагрузкой: V = ЭДС(soc) - I * R; под нагрузкой напряжение
//    ниже, разница ровно I * R.
TEST(battery_sag_under_load)
{
    BatteryModel loaded(test_params());
    BatteryModel idle(test_params());

    const float cmd[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    loaded.set_thrust(cmd);  // I = 10.5 А
    const float zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    idle.set_thrust(zero);

    const double v_loaded = loaded.voltage_v();
    const double v_idle = idle.voltage_v();
    CHECK_NEAR(v_loaded, loaded.open_circuit_v() - loaded.current_a() * 0.1, 1e-9);
    CHECK(v_loaded < v_idle);  // просадка от тяги
    CHECK_NEAR(v_idle - v_loaded, (loaded.current_a() - idle.current_a()) * 0.1, 1e-9);
}

// 3. Монотонный разряд: под постоянной нагрузкой soc строго убывает, а
//    напряжение монотонно падает; без нагрузки (idle == 0) всё постоянно.
TEST(battery_monotone_discharge_under_load)
{
    BatteryModel m(test_params());
    const float cmd[4] = {0.5f, 0.5f, 0.5f, 0.5f};  // I = 0.5 + 10 * 0.5 = 5.5 А
    m.set_thrust(cmd);

    double prev_soc = m.soc();
    double prev_v = m.voltage_v();
    for (int i = 0; i < 100000; ++i) {  // 1000 с
        CHECK(m.update(kDt));
        CHECK(m.soc() < prev_soc);        // заряд строго убывает
        CHECK(m.voltage_v() < prev_v);    // напряжение монотонно падает
        prev_soc = m.soc();
        prev_v = m.voltage_v();
    }

    // Без нагрузки и без собственного расхода заряд не тратится.
    BatteryModelParams p = test_params();
    p.idle_current_a = 0.0;
    BatteryModel idle(p);
    const float zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    idle.set_thrust(zero);
    const double soc0 = idle.soc();
    const double v0 = idle.voltage_v();
    for (int i = 0; i < 10000; ++i) {
        CHECK(idle.update(kDt));
    }
    CHECK_NEAR(idle.soc(), soc0, 1e-12);
    CHECK_NEAR(idle.voltage_v(), v0, 1e-12);
}

// 4. Пустой заряд: soc ограничен нулём снизу, разряд прекращается,
//    update() сигнализирует «батарея пуста», напряжение не уходит в минус.
TEST(battery_empty_clamps)
{
    BatteryModelParams p = test_params(100.0);  // 100 А*с
    p.idle_current_a = 0.0;
    BatteryModel m(p);

    const float cmd[4] = {1.0f, 1.0f, 1.0f, 1.0f};  // I = 10 А -> пуста через 10 с
    m.set_thrust(cmd);

    bool empty_seen = false;
    for (int i = 0; i < 2000; ++i) {  // 20 с — двойной запас
        const bool ok = m.update(kDt);
        CHECK(m.soc() >= 0.0);
        if (!ok) {
            empty_seen = true;
            CHECK(m.empty());
            CHECK_NEAR(m.soc(), 0.0, 1e-12);
        }
    }
    CHECK(empty_seen);
    // На пустом заряде: V = emf_empty - I * R, не ниже нуля.
    CHECK_NEAR(m.voltage_v(), p.emf_empty_v - m.current_a() * p.internal_resistance_ohm, 1e-9);
    CHECK(m.voltage_v() >= 0.0);
}

int main()
{
    return testfw::run_all();
}
