// Монитор безопасности (роли ACTIVE/STANDBY + pan-pan таймеры): см. заголовок.

#include "core/failsafe/failsafe.hpp"

#include "blimp_config.h"

#include <cstdint>

namespace blimp::failsafe {
namespace {

// Один тик тишины источника: сигнал есть -> сброс, нет -> +1 (с насыщением,
// чтобы длинные прогоны не переполняли счётчик).
uint32_t tick_silence(uint32_t ticks, bool signal_ok)
{
    if (signal_ok) {
        return 0;
    }
    return ticks < UINT32_MAX ? ticks + 1 : UINT32_MAX;
}

// Тишина «ни одного сигнала»: сколько тиков молчат ВСЕ источники сразу
// (минимум счётчиков = время с последнего сигнала ЛЮБОГО из источников).
uint32_t all_silent_ticks(uint32_t rc, uint32_t radio, uint32_t heartbeat)
{
    uint32_t m = rc;
    if (radio < m) {
        m = radio;
    }
    if (heartbeat < m) {
        m = heartbeat;
    }
    return m;
}

}  // namespace

Timeouts default_timeouts()
{
    // Номинальный T модели («ни одного сигнала > T сек») — тот же, что
    // «Точное Т текущего кода»: BLIMP_RC_TIMEOUT_MS при BLIMP_LOOP_HZ.
    // Перевод мс -> тики суперцикла: детерминированные таймеры, не wall-clock.
    Timeouts t;
    t.pan_pan_ticks = static_cast<uint32_t>(
        static_cast<uint64_t>(BLIMP_RC_TIMEOUT_MS) * BLIMP_LOOP_HZ / 1000U);
    // «Удержание -> посадка»: этап удержания длится номинальный T, затем
    // посадка (уточнение таймингов — задача интеграции/сим-сценариев).
    t.land_ticks = t.pan_pan_ticks;
    return t;
}

Monitor::Monitor() : Monitor(default_timeouts()) {}

Monitor::Monitor(const Timeouts &timeouts) : timeouts_(timeouts) {}

void Monitor::set_timeouts(const Timeouts &timeouts)
{
    timeouts_ = timeouts;
}

void Monitor::set_role(Role role)
{
    assigned_role_ = role;
}

Action Monitor::update(const Inputs &in)
{
    // Pan-pan таймеры: по одному на каждый источник сигнала (тик = вызов).
    rc_silence_ticks_ = tick_silence(rc_silence_ticks_, in.rc_ok);
    radio_silence_ticks_ = tick_silence(radio_silence_ticks_, in.radio_ok);
    heartbeat_silence_ticks_ =
        tick_silence(heartbeat_silence_ticks_, in.heartbeat_ok);

    // Эффективная роль: назначение земли + локальный признак switch-away
    // (радиолинк пульта жив, но каналы не наши — Model Match mismatch ->
    // пилот переключился на соседа, не пропал -> STANDBY).
    role_ = (assigned_role_ == Role::Standby || (in.radio_ok && !in.model_match))
                ? Role::Standby
                : Role::Active;

    // Pan-pan: ни одного сигнала (RC + радио-статус + наземный heartbeat)
    // дольше T тиков. Отдельный класс отказа (молчит всё) — приоритет над
    // «потеря RC» и действие в ОБЕИХ ролях: удержание -> посадка.
    const bool any_signal = in.rc_ok || in.radio_ok || in.heartbeat_ok;
    if (!any_signal) {
        const uint32_t silence = all_silent_ticks(
            rc_silence_ticks_, radio_silence_ticks_, heartbeat_silence_ticks_);
        // Насыщающее сложение: защита от переполнения суммы таймаутов.
        uint32_t land_at = timeouts_.pan_pan_ticks + timeouts_.land_ticks;
        if (land_at < timeouts_.pan_pan_ticks) {
            land_at = UINT32_MAX;
        }
        if (silence > land_at) {
            // Этап «посадка»: терминальное действие — стоп моторов (Kill);
            // отдельное посадочное поведение (снижение) — за control-слоем.
            phase_ = Phase::Land;
            return Action::Kill;
        }
        if (silence > timeouts_.pan_pan_ticks) {
            // Этап «удержание»: Hold применим здесь и при потере UWB/батареи.
            phase_ = Phase::Hold;
            return Action::Hold;
        }
        // Окно наблюдения: пан-пан ещё не объявлен; «потеря RC» не действует
        // (молчит всё — не тот класс), независимые failsafe — ниже.
        phase_ = Phase::Normal;
    } else {
        phase_ = Phase::Normal;
    }

    // Потеря RC = Kill (немедленный стоп моторов) — зафиксированная модель.
    // Условие: RC молчит, но инфраструктура связи жива. В STANDBY тишина RC
    // ожидаема (пульт у другого) — это не failsafe: продолжаем текущий режим.
    if (any_signal && !in.rc_ok && role_ == Role::Active) {
        return Action::Kill;
    }

    // Независимые failsafe каждого аппарата: потеря UWB / низкая батарея —
    // удержание текущего поведения (как и раньше — немедленно).
    if (!in.uwb_ok || !in.battery_ok) {
        return Action::Hold;
    }
    return Action::None;
}

}  // namespace blimp::failsafe
