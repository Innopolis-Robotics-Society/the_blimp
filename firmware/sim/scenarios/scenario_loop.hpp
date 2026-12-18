#pragma once

// Сценарный контур сима (B4, issue #18): виртуальный аппарат для
// регрессионных сценариев failsafe / position hold / миссий / N аппаратов.
//
// Один шаг = один тик суперцикла (порядок как в src/main.cpp и
// sim/sitl/manual_loop): задание (ручное или position hold) -> оценка
// состояния -> failsafe (полный набор входов) -> control -> mixer ->
// моторные команды (MotorOutput: арминг + failsafe) -> физика -> состояние.
//
// Отличия от sim/sitl/manual_loop (зачем отдельный контур):
//   * инъекция сигналов/отказов в монитор failsafe (rc/radio/heartbeat/
//     model_match/uwb/battery) — сценарии потери RC, pan-pan, switch-away;
//   * роль флота (ACTIVE/STANDBY) — сценарии переключения пульта;
//   * задание position hold (setpoint из путепoint-ов миссии) — сценарии
//     удержания позиции и «миссии из точек».
//
// Оценка состояния — из физики («истина»), как в manual_loop: сенсорные
// модели (sim/sensors) в сценарный контур не подключены (их поведение
// покрыто tests/test_sensors_*). Детерминизм: фиксированный dt на шаг, без
// wall-clock; случайность — только в физике (ветер с seed, см. sim/physics).
//
// Управляемость (важно для сценариев, см. handoff): геометрия моторов
// sim/physics даёт тягу в плоскости корпуса и момент рыскания — управляемы
// ось x (при удержанном курсе) и курс; по осям y/z управляющего воздействия
// нет, поэтому сценарии удержания/миссий используют x + курс, а возмущения
// — по управляемой оси.

#include "../physics/physics.hpp"

#include "core/control/control.hpp"
#include "core/estimator/estimator.hpp"
#include "core/failsafe/failsafe.hpp"
#include "core/mixer/mixer.hpp"
#include "core/motors/motor_output.hpp"
#include "core/rc/crsf.hpp"

#include <cstddef>
#include <cstdint>

namespace blimp::sim::scenario {

// Конвенция каналов пульта: ch1=roll, ch2=pitch, ch3=throttle/forward,
// ch4=yaw (как в sim/sitl/manual_loop и src/main.cpp). Арминг — канал
// BLIMP_RC_ARM_CH (src/blimp_config.h), индекс с нуля — BLIMP_RC_ARM_CH - 1.
constexpr size_t kRcChRoll = 0;
constexpr size_t kRcChPitch = 1;
constexpr size_t kRcChForward = 2;
constexpr size_t kRcChYaw = 3;

// Стик-значения пульта -> каналы RC для инъекции в контур (масштаб CRSF:
// norm = (us - 1500) / 512, диапазон rc::kRcUsMin..kRcUsMax; арминг —
// arm_switch_us, пороги core/motors/motor_output.hpp).
rc::RcChannels channels_from_sticks(float roll, float pitch, float forward,
                                    float yaw, uint16_t arm_switch_us);

// Входы одного тика сценарного контура: каналы пульта + признаки свежести
// сигналов для монитора failsafe (инъекции отказов) + задание position hold.
// Агрегатная инициализация «по умолчанию» — все сигналы живы, ручной режим.
struct ScenarioInput {
    rc::RcChannels rc{};  // каналы пульта (как будто их декодировал rc::Parser)
    bool rc_ok = true;        // свежие каналы пульта
    bool radio_ok = true;     // радио-статус свежий (RADIO_STATUS/link-stats)
    bool heartbeat_ok = true; // наземный heartbeat свежий
    bool model_match = true;  // каналы «наши» (Model Match)
    bool uwb_ok = true;       // свежая валидная позиция UWB
    bool battery_ok = true;   // напряжение в норме
    bool position_hold = false;          // false — ручной режим (стик → оси)
    float target_m[3] = {0.0f, 0.0f, 0.0f};  // setpoint position hold
};

// Виртуальный аппарат сценария: настоящие модули ядра (control/mixer/
// motors/failsafe) вокруг физики сима, с инъекцией сигналов и ролей.
class Vehicle {
public:
    explicit Vehicle(Physics &physics,
                     const failsafe::Timeouts &timeouts = failsafe::default_timeouts())
        : physics_(physics), failsafe_(timeouts) {}

    // Роль флота назначает земля (в сценариях — драйвер теста).
    void set_role(failsafe::Role role) { failsafe_.set_role(role); }

    // Один тик суперцикла (см. комментарий вверху файла).
    void step(const ScenarioInput &in, double dt_s);

    // Наблюдаемое состояние (телеметрия и сценарии).
    const PhysicsState &state() const { return physics_.state(); }
    const estimator::State &estimate() const { return estimate_; }
    const mixer::Axes &last_axes() const { return axes_; }
    failsafe::Action last_action() const { return action_; }
    failsafe::Phase phase() const { return failsafe_.phase(); }
    failsafe::Role role() const { return failsafe_.role(); }
    bool armed() const { return motor_output_.armed(); }
    // Тяга мотора (0..2047, DShot) после политики вывода; 0 — стоп.
    uint16_t throttle(size_t motor) const { return motor_output_.throttle(motor); }

private:
    Physics &physics_;
    control::Controller controller_;
    mixer::Mixer mixer_;
    motors::MotorOutput motor_output_;
    failsafe::Monitor failsafe_;
    estimator::State estimate_;
    mixer::Axes axes_;
    failsafe::Action action_ = failsafe::Action::None;
};

}  // namespace blimp::sim::scenario
