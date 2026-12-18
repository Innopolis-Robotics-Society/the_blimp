#pragma once

// Ручной контур «стик → моторы» в цикле SITL — та же прошивка, что на борту.
//
// Один шаг = один тик суперцикла (порядок как в src/main.cpp):
//   RC-каналы (стик) -> control (passthrough/manual) -> mixer ->
//   моторные команды (MotorOutput: арминг + failsafe) -> физика -> состояние.
//
// RC-вход моделируется минимально: значения каналов инжектируются напрямую
// в контур ядра (rc_channels_from_sticks) — как будто их декодировал
// rc::Parser. Сенсорные модели (IMU/UWB) подключаются позже (B4): пока
// оценка состояния берётся из физики (истина).
//
// Детерминизм: фиксированный dt на шаг, без RNG и wall-clock — сценарии
// воспроизводимы побитово (см. tests/test_sitl_manual.cpp).

#include "../physics/physics.hpp"

#include "core/control/control.hpp"
#include "core/estimator/estimator.hpp"
#include "core/failsafe/failsafe.hpp"
#include "core/mixer/mixer.hpp"
#include "core/motors/motor_output.hpp"
#include "core/rc/crsf.hpp"

#include <cstddef>
#include <cstdint>

namespace blimp::sim {

// Конвенция каналов пульта: ch1=roll, ch2=pitch, ch3=throttle/forward,
// ch4=yaw (как в src/main.cpp). Арминг — канал BLIMP_RC_ARM_CH
// (src/blimp_config.h), индекс с нуля — BLIMP_RC_ARM_CH - 1.
constexpr size_t kRcChRoll = 0;
constexpr size_t kRcChPitch = 1;
constexpr size_t kRcChForward = 2;
constexpr size_t kRcChYaw = 3;

// Нормализованная ось [-1..1] -> ширина импульса, мкс (масштаб rc/crsf.hpp:
// norm = (us - 1500) / 512, диапазон kRcUsMin..kRcUsMax).
uint16_t stick_to_us(float norm);

// Стик-значения пульта -> каналы RC для инъекции в контур ядра.
// arm_switch_us — переключатель арминга, мкс (>= kArmSwitchUs — арминг,
// < kDisarmSwitchUs — разарминг, см. core/motors/motor_output.hpp).
rc::RcChannels rc_channels_from_sticks(float roll, float pitch, float forward,
                                       float yaw, uint16_t arm_switch_us);

// Ручной контур: собирает настоящие модули ядра (control/mixer/motors/
// failsafe) вокруг физики сима. Телеметрия читает state()/last_axes().
class ManualLoop {
public:
    explicit ManualLoop(Physics &physics) : physics_(physics) {}

    // Один тик суперцикла: RC -> ... -> моторы -> физика (см. выше).
    void step(const rc::RcChannels &rc, double dt_s);

    // Наблюдаемое состояние (телеметрия и сценарии).
    const PhysicsState &state() const { return physics_.state(); }
    const estimator::State &estimate() const { return estimate_; }
    const mixer::Axes &last_axes() const { return axes_; }
    failsafe::Action last_action() const { return action_; }
    bool armed() const { return motor_output_.armed(); }
    // Тяга мотора (0..2047, DShot) после политики вывода; 0 — стоп.
    uint16_t throttle(size_t motor) const { return motor_output_.throttle(motor); }

private:
    Physics &physics_;
    control::Controller controller_;
    control::Setpoint setpoint_;
    mixer::Mixer mixer_;
    motors::MotorOutput motor_output_;
    failsafe::Monitor failsafe_;
    estimator::State estimate_;
    mixer::Axes axes_;
    failsafe::Action action_ = failsafe::Action::None;
};

}  // namespace blimp::sim
