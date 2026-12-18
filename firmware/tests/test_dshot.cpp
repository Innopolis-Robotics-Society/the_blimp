#include "test_framework.hpp"

#include "core/motors/motor_output.hpp"

using blimp::motors::dshot_frame;
using blimp::motors::dshot_bit_cycles;
using blimp::motors::MotorOutput;

namespace {

TEST(dshot_frame_known_vectors)
{
    // Классические векторы DShot (11 бит тяги + бит телеметрии + CRC xor-ниббл).
    CHECK(dshot_frame(0, false) == 0x0000);
    CHECK(dshot_frame(1047, false) == 0x82E4);
    CHECK(dshot_frame(0, true) == 0x0011);
    CHECK(dshot_frame(2047, true) == 0xFFFF);
}

TEST(dshot_frame_clamps_throttle)
{
    CHECK(dshot_frame(5000, false) == dshot_frame(2047, false));
}

TEST(dshot_bit_cycles_rate_in_kbps)
{
    // 216 МГц / 600 кбит/с = 360 тактов/бит (1.67 мкс); ставка — КБИТ/с!
    CHECK(blimp::motors::dshot_bit_cycles(216000000U, 600U) == 360U);
    CHECK(blimp::motors::dshot_bit_cycles(216000000U, 300U) == 720U);
    CHECK(blimp::motors::dshot_bit_cycles(216000000U, 150U) == 1440U);
    CHECK(blimp::motors::dshot_bit_cycles(84000000U, 600U) == 140U);
    CHECK(blimp::motors::dshot_bit_cycles(216000000U, 0U) == 0U);  // защита от деления на 0
}

TEST(motor_output_disarmed_is_stop)
{
    MotorOutput mo;
    const float mix[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    mo.update(mix, blimp::failsafe::Action::None, 0.01f);
    for (size_t i = 0; i < blimp::motors::kMotors; ++i) {
        CHECK(mo.throttle(i) == 0);
        CHECK(mo.frame(i) == 0x0000);
    }
    CHECK(!mo.armed());
}

TEST(motor_output_arming_maps_range)
{
    MotorOutput mo;
    mo.set_armed(true);
    const float mix[4] = {1.0f, 0.5f, 0.0f, 2.0f};
    for (int i = 0; i < 300; ++i) {  // 3 с — сглаживание вышло на цель
        mo.update(mix, blimp::failsafe::Action::None, 0.01f);
    }
    CHECK(mo.throttle(0) == 2047);
    CHECK(mo.throttle(1) == 1048);   // 48 + round(0.5 * 1999)
    CHECK(mo.throttle(2) == 48);     // холостой ход, не «стоп»
    CHECK(mo.throttle(3) == 2047);   // кламп >1
    CHECK(mo.frame(0) == dshot_frame(2047, false));
}

TEST(motor_output_hold_keeps_last)
{
    MotorOutput mo;
    mo.set_armed(true);
    const float mix1[4] = {0.5f, 0.5f, 0.5f, 0.5f};
    for (int i = 0; i < 300; ++i) {  // вышли на 0.5
        mo.update(mix1, blimp::failsafe::Action::None, 0.01f);
    }
    const float mix2[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    mo.update(mix2, blimp::failsafe::Action::Hold, 0.01f);
    CHECK(mo.throttle(0) == 1048);
    // Hold закончился — смеситель снова главный.
    for (int i = 0; i < 300; ++i) {
        mo.update(mix2, blimp::failsafe::Action::None, 0.01f);
    }
    CHECK(mo.throttle(0) == 2047);
}

TEST(motor_output_kill_stops_and_disarms)
{
    MotorOutput mo;
    mo.set_armed(true);
    const float mix[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    mo.update(mix, blimp::failsafe::Action::None, 0.01f);
    mo.update(mix, blimp::failsafe::Action::Kill, 0.01f);
    CHECK(!mo.armed());
    for (size_t i = 0; i < blimp::motors::kMotors; ++i) {
        CHECK(mo.throttle(i) == 0);
    }
    // Без повторного арминга тяги нет.
    mo.update(mix, blimp::failsafe::Action::None, 0.01f);
    CHECK(mo.throttle(0) == 0);
    mo.set_armed(true);
    for (int i = 0; i < 300; ++i) {
        mo.update(mix, blimp::failsafe::Action::None, 0.01f);
    }
    CHECK(mo.throttle(0) == 2047);
}

TEST(motor_output_arming_switch_edges)
{
    MotorOutput mo;
    using blimp::failsafe::Action;
    mo.update_arming(1500, Action::Hold);  // середина — без изменений
    CHECK(!mo.armed());
    mo.update_arming(1800, Action::Hold);  // фронт вверх — арминг
    CHECK(mo.armed());
    mo.update_arming(1500, Action::Hold);
    CHECK(mo.armed());
    mo.update_arming(1100, Action::Hold);  // вниз — разарминг
    CHECK(!mo.armed());
}

TEST(motor_output_kill_requires_switch_cycle)
{
    MotorOutput mo;
    const float mix[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    using blimp::failsafe::Action;
    mo.update_arming(1800, Action::Hold);
    CHECK(mo.armed());
    mo.update_arming(1800, Action::Kill);  // потеря RC на взлёте
    CHECK(!mo.armed());
    // Переключатель всё ещё «вверх» — повторный арминг запрещён (латч).
    mo.update_arming(1800, Action::Hold);
    mo.update(mix, Action::Hold, 0.01f);
    CHECK(!mo.armed());
    // Полный цикл: вниз (снять латч) — потом вверх.
    mo.update_arming(1100, Action::Hold);
    mo.update_arming(1800, Action::Hold);
    CHECK(mo.armed());
}

TEST(motor_output_repeated_kills_do_not_poison_latch)
{
    // Сценарий стенда: RC приходит только при движениях, в паузах — Kill
    // каждый тик. Латч не должен «отравляться»: при переключателе «вниз»
    // он снимается после каждого Kill, фронт «вверх» армит.
    MotorOutput mo;
    using blimp::failsafe::Action;
    for (int i = 0; i < 100; ++i) {
        mo.update_arming(1000, Action::Kill);  // тишина на линке, тумблер внизу
    }
    CHECK(!mo.armed());
    mo.update_arming(2000, Action::Hold);  // фронт вверх при живом линке
    CHECK(mo.armed());
}

TEST(motor_output_throttle_is_smoothed)
{
    // RC приходит ступенями: тяга должна набираться ПЛАВНО, а не скачком.
    MotorOutput mo;
    mo.set_armed(true);
    const float mix[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    mo.update(mix, blimp::failsafe::Action::None, 0.01f);
    const uint16_t first = mo.throttle(0);
    CHECK(first > 48);            // уже тронулся
    CHECK(first < 2047);          // но не мгновенно в полную
    for (int i = 0; i < 200; ++i) {  // 2 с — вышел на цель
        mo.update(mix, blimp::failsafe::Action::None, 0.01f);
    }
    CHECK(mo.throttle(0) == 2047);
    // Kill — стоп мгновенно, без сглаживания.
    mo.update(mix, blimp::failsafe::Action::Kill, 0.01f);
    CHECK(mo.throttle(0) == 0);
}

TEST(motor_output_disarm_clears)
{
    MotorOutput mo;
    mo.set_armed(true);
    const float mix[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    mo.update(mix, blimp::failsafe::Action::None, 0.01f);
    mo.set_armed(false);
    CHECK(mo.throttle(0) == 0);
}

}  // namespace

int main()
{
    return testfw::run_all();
}
