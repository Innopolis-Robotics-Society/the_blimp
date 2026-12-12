// Регрессионный сценарий N аппаратов в одном прогоне (B4, issue #18):
// два виртуальных аппарата с in-memory blimpnet (обмен пакетами через
// существующий net-стек в памяти: src/core/net, net::MemMedium — общий
// «эфир») и НЕЗАВИСИМЫМИ failsafe (модель — GLOSSARY.md, software-plan §3.6).
//
// Тайминг (dt = 0.01, 100 Гц):
//   t < 3 с  : оба летят (ручной режим), телеметрия kMsgTelemetry каждые
//              0.2 с в обе стороны;
//   t = 3 с  : A теряет RC (инфраструктура связи жива) -> потеря RC = Kill;
//              B не затронут (независимые failsafe);
//   t = 4 с  : A -> B команда kMsgCommand (need_ack) — радиолинк жив
//              независимо от RC; B подтверждает (ACK в памяти);
//   t = 5 с  : B — pan-пан (молчат RC + радио-статус + heartbeat) ->
//              Hold (t = 7 с) -> Land/Kill (t = 8 с) по своему таймингу.
//
// Детерминизм: фиксированный dt, порывы ветра — ГСЧ с seed, без wall-clock;
// сценарий 2 проверяет побитовую воспроизводимость всего прогона (физика,
// переходы failsafe, журналы приёма net).
//
// Физика и сценарный контур компилируются в этот translation unit напрямую
// (образец — tests/test_sitl_manual.cpp); net-стек — header-only.
// Упрощение (см. handoff): сигналы монитора failsafe (RC/радио/heartbeat) —
// инжектируемые флаги сценария, а не трафик blimpnet.

#include "../sim/physics/physics.hpp"
#include "../sim/physics/physics.cpp"
#include "../sim/scenarios/scenario_loop.hpp"
#include "../sim/scenarios/scenario_loop.cpp"
#include "../sim/scenarios/fleet_net.hpp"

#include "test_framework.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

using blimp::failsafe::Action;
using blimp::failsafe::Phase;
using blimp::failsafe::Timeouts;
using blimp::sim::Params;
using blimp::sim::Physics;
using blimp::sim::PhysicsState;
using blimp::sim::scenario::channels_from_sticks;
using blimp::sim::scenario::NetNode;
using blimp::sim::scenario::ScenarioInput;
using blimp::sim::scenario::Vehicle;

namespace net = blimp::net;

namespace {

constexpr double kDt = 0.01;  // фиксированный шаг, 100 Гц
constexpr uint16_t kArmSwitchHighUs = 1800;

// Компактные таймауты пан-пан (в тиках сим-цикла): окно 2 с, удержание 2 с,
// посадка 1 с при dt = 0.01.
Timeouts fast_timeouts()
{
    Timeouts t;
    t.pan_pan_ticks = 200;
    t.land_ticks = 100;
    return t;
}

ScenarioInput nominal_input(float forward)
{
    ScenarioInput in;
    in.rc = channels_from_sticks(0.0f, 0.0f, forward, 0.0f, kArmSwitchHighUs);
    return in;
}

void put_u32_le(uint8_t *out, uint32_t v)
{
    out[0] = static_cast<uint8_t>(v);
    out[1] = static_cast<uint8_t>(v >> 8);
    out[2] = static_cast<uint8_t>(v >> 16);
    out[3] = static_cast<uint8_t>(v >> 24);
}

// Телеметрия kMsgTelemetry: номер тика + позиция x, мм (little-endian).
void send_telemetry(NetNode &node, int step, double x_m)
{
    uint8_t payload[8];
    put_u32_le(payload, static_cast<uint32_t>(step));
    put_u32_le(payload + 4, static_cast<uint32_t>(static_cast<int32_t>(x_m * 1000.0)));
    node.send(net::kNodeBroadcast, net::kMsgTelemetry, payload, sizeof payload, false);
}

bool states_equal(const PhysicsState &a, const PhysicsState &b)
{
    return a.x_m == b.x_m && a.y_m == b.y_m && a.z_m == b.z_m &&
           a.yaw_rad == b.yaw_rad && a.vx_mps == b.vx_mps &&
           a.vy_mps == b.vy_mps && a.vz_mps == b.vz_mps &&
           a.yaw_rate_rps == b.yaw_rate_rps && a.roll_rad == b.roll_rad &&
           a.pitch_rad == b.pitch_rad && a.qw == b.qw && a.qx == b.qx &&
           a.qy == b.qy && a.qz == b.qz &&
           a.roll_rate_rps == b.roll_rate_rps &&
           a.pitch_rate_rps == b.pitch_rate_rps;
}

bool rx_equal(const NetNode::RxMsg &a, const NetNode::RxMsg &b)
{
    return a.src == b.src && a.type == b.type && a.seq == b.seq &&
           a.len == b.len &&
           std::memcmp(a.data, b.data, NetNode::kRxDumpLen) == 0;
}

// Наблюдения прогона флота (для проверок и сравнения детерминизма).
struct FleetResult {
    PhysicsState state_a, state_b;
    int a_first_kill_step = -1;
    int b_first_hold_step = -1;
    int b_first_kill_step = -1;
    bool a_phase_always_normal = true;  // потеря RC — не пан-пан
    // Снимок середины: A уже убит, B ещё в штатном режиме.
    Action a_action_mid = Action::None;
    Action b_action_mid = Action::None;
    bool a_armed_mid = false;
    bool b_armed_mid = false;
    // Обмен пакетами.
    size_t b_telemetry_from_a = 0;
    size_t a_telemetry_from_b = 0;
    size_t b_commands_from_a = 0;
    uint32_t a_acked = 0;
    uint32_t b_ack_sent = 0;
    // Полные журналы приёма (побитовое сравнение прогонов).
    NetNode::RxMsg a_rx[NetNode::kMaxRx] = {};
    NetNode::RxMsg b_rx[NetNode::kMaxRx] = {};
    size_t a_rx_count = 0;
    size_t b_rx_count = 0;
};

void run_fleet(FleetResult &out)
{
    net::MemMedium ether;  // общий «эфир»: in-memory blimpnet

    // Порывы ветра с разными seed — обстановка непокойная, но детерминированная.
    Params pa;
    pa.wind_gust_mps = 0.2;
    pa.wind_gust_tau_s = 2.0;
    pa.wind_seed = 7;
    Params pb;
    pb.wind_gust_mps = 0.2;
    pb.wind_gust_tau_s = 2.0;
    pb.wind_seed = 11;

    Physics physics_a(pa);
    Physics physics_b(pb);
    Vehicle veh_a(physics_a, fast_timeouts());
    Vehicle veh_b(physics_b, fast_timeouts());
    NetNode node_a(ether, 1);  // SysID 1
    NetNode node_b(ether, 2);  // SysID 2

    ScenarioInput in_a = nominal_input(0.5f);
    ScenarioInput in_b = nominal_input(0.4f);

    constexpr int kSteps = 900;  // 9 с прогона
    for (int step = 0; step < kSteps; ++step) {
        // Телеметрия каждые 0.2 с от каждого аппарата.
        if (step % 20 == 0) {
            send_telemetry(node_a, step, physics_a.state().x_m);
            send_telemetry(node_b, step, physics_b.state().x_m);
        }
        // t = 4 с: команда A -> B с подтверждением (радиолинк жив
        // независимо от потери RC).
        if (step == 400) {
            const uint8_t cmd[4] = {0xC0, 0xFF, 0xEE, 0x01};
            CHECK(node_a.send(2, net::kMsgCommand, cmd, sizeof cmd, true) !=
                  net::kSeqInvalid);
        }
        // t = 3 с: A теряет RC (инфраструктура связи жива).
        if (step >= 300) {
            in_a.rc_ok = false;
        }
        // t = 5 с: B — pan-пан (молчат все три сигнала).
        if (step >= 500) {
            in_b.rc_ok = false;
            in_b.radio_ok = false;
            in_b.heartbeat_ok = false;
        }

        veh_a.step(in_a, kDt);
        veh_b.step(in_b, kDt);
        ether.pump();
        node_a.tick(static_cast<uint32_t>(step * 10));  // модельное время, мс
        node_b.tick(static_cast<uint32_t>(step * 10));

        // Наблюдаемость переходов failsafe.
        if (veh_a.last_action() == Action::Kill && out.a_first_kill_step < 0) {
            out.a_first_kill_step = step;
        }
        if (veh_b.last_action() == Action::Hold && out.b_first_hold_step < 0) {
            out.b_first_hold_step = step;
        }
        if (veh_b.last_action() == Action::Kill && out.b_first_kill_step < 0) {
            out.b_first_kill_step = step;
        }
        if (veh_a.phase() != Phase::Normal) {
            out.a_phase_always_normal = false;
        }
        if (step == 450) {
            out.a_action_mid = veh_a.last_action();
            out.b_action_mid = veh_b.last_action();
            out.a_armed_mid = veh_a.armed();
            out.b_armed_mid = veh_b.armed();
        }
    }

    out.state_a = physics_a.state();
    out.state_b = physics_b.state();

    // Итоги обмена пакетами.
    for (size_t i = 0; i < node_b.rx_count(); ++i) {
        const NetNode::RxMsg *m = node_b.rx_at(i);
        if (m == nullptr) {
            break;  // журнал приёма переполнен — копируем только его
        }
        if (m->src == 1 && m->type == net::kMsgTelemetry) {
            ++out.b_telemetry_from_a;
        }
        if (m->src == 1 && m->type == net::kMsgCommand) {
            ++out.b_commands_from_a;
        }
        out.b_rx[i] = *m;
    }
    out.b_rx_count = node_b.rx_count();
    for (size_t i = 0; i < node_a.rx_count(); ++i) {
        const NetNode::RxMsg *m = node_a.rx_at(i);
        if (m == nullptr) {
            break;
        }
        if (m->src == 2 && m->type == net::kMsgTelemetry) {
            ++out.a_telemetry_from_b;
        }
        out.a_rx[i] = *m;
    }
    out.a_rx_count = node_a.rx_count();
    out.a_acked = node_a.stats().acked;
    out.b_ack_sent = node_b.stats().ack_sent;
}

}  // namespace

// 1. Два аппарата в одном прогоне: обмен пакетами через in-memory blimpnet и
//    независимые failsafe — потеря RC у A = Kill, B продолжает полёт; у B —
//    свой pan-пан (Hold -> Land) по своему таймингу.
TEST(fleet_two_vehicles_exchange_packets_and_fail_independently)
{
    FleetResult r;
    run_fleet(r);

    // A: потеря RC = Kill с первого тика отказа (t = 3 с, шаг 300);
    //    класс отказа — не пан-пан.
    CHECK(r.a_first_kill_step == 300);
    CHECK(r.a_phase_always_normal);

    // Независимые failsafe: на шаге 450 A уже убит, B — в штатном режиме.
    CHECK(r.a_action_mid == Action::Kill);
    CHECK(!r.a_armed_mid);
    CHECK(r.b_action_mid == Action::None);
    CHECK(r.b_armed_mid);

    // B: свой pan-пан — Hold (шаг 700) -> Land/Kill (шаг 800).
    CHECK(r.b_first_hold_step == 700);
    CHECK(r.b_first_kill_step == 800);

    // Обмен пакетами через net-стек в памяти: телеметрия в обе стороны,
    // команда A -> B с подтверждением (ACK).
    CHECK(r.b_telemetry_from_a >= 20);
    CHECK(r.a_telemetry_from_b >= 20);
    CHECK(r.b_commands_from_a == 1);
    CHECK(r.a_acked >= 1);     // ACK вернулся к A
    CHECK(r.b_ack_sent >= 1);  // B подтвердил приём
}

// 2. Побитовая воспроизводимость: два прогона флота (порывы ветра с seed,
//    переходы failsafe, обмен пакетами) идентичны побитово — состояние
//    физики, шаги переходов и журналы приёма net.
TEST(fleet_scenario_is_bitwise_reproducible)
{
    FleetResult a;
    run_fleet(a);
    FleetResult b;
    run_fleet(b);

    CHECK(states_equal(a.state_a, b.state_a));
    CHECK(states_equal(a.state_b, b.state_b));
    CHECK(a.a_first_kill_step == b.a_first_kill_step);
    CHECK(a.b_first_hold_step == b.b_first_hold_step);
    CHECK(a.b_first_kill_step == b.b_first_kill_step);
    CHECK(a.a_rx_count == b.a_rx_count);
    CHECK(a.b_rx_count == b.b_rx_count);
    bool rx_same = true;
    for (size_t i = 0; i < a.a_rx_count && i < NetNode::kMaxRx; ++i) {
        rx_same = rx_same && rx_equal(a.a_rx[i], b.a_rx[i]);
    }
    for (size_t i = 0; i < a.b_rx_count && i < NetNode::kMaxRx; ++i) {
        rx_same = rx_same && rx_equal(a.b_rx[i], b.b_rx[i]);
    }
    CHECK(rx_same);
}

int main()
{
    return testfw::run_all();
}
