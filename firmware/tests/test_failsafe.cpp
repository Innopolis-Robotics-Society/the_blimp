#include "test_framework.hpp"

#include "core/failsafe/failsafe.hpp"

using blimp::failsafe::Action;
using blimp::failsafe::Inputs;
using blimp::failsafe::Monitor;
using blimp::failsafe::Role;

TEST(all_ok_gives_none)
{
    Monitor mon;
    CHECK(mon.update(Inputs{}) == Action::None);
}

TEST(rc_loss_kills)
{
    Monitor mon;
    Inputs in;
    in.rc_ok = false;
    CHECK(mon.update(in) == Action::Kill);
}

TEST(uwb_or_battery_loss_holds)
{
    Monitor mon;
    Inputs in;
    in.uwb_ok = false;
    CHECK(mon.update(in) == Action::Hold);

    in = Inputs{};
    in.battery_ok = false;
    CHECK(mon.update(in) == Action::Hold);
}

TEST(kill_wins_over_hold)
{
    // Потеря RC (при живой связи) — Kill даже при потере UWB: потеря RC —
    // всегда Kill, Hold при потере RC отменён зафиксированной моделью.
    Monitor mon;
    Inputs in;
    in.rc_ok = false;
    in.uwb_ok = false;
    CHECK(mon.update(in) == Action::Kill);
}

TEST(standby_rc_loss_is_not_failsafe)
{
    // Пульт у другого аппарата: тишина RC ожидаема — не failsafe, продолжаем
    // текущий режим (None), ждём очереди.
    Monitor mon;
    mon.set_role(Role::Standby);
    Inputs in;
    in.rc_ok = false;
    for (int i = 0; i < 50; ++i) {
        CHECK(mon.update(in) == Action::None);
    }
    CHECK(mon.role() == Role::Standby);
}

TEST(ground_role_switch_is_not_latched)
{
    // Роль назначает земля; переключение осознанное — старый ACTIVE уходит
    // в STANDBY и НЕ получает failsafe по RC.
    Monitor mon;
    Inputs in;
    in.rc_ok = false;
    CHECK(mon.update(in) == Action::Kill);

    mon.set_role(Role::Standby);
    CHECK(mon.update(in) == Action::None);
    CHECK(mon.role() == Role::Standby);

    mon.set_role(Role::Active);
    CHECK(mon.update(in) == Action::Kill);
    CHECK(mon.role() == Role::Active);
}

TEST(switch_away_by_model_match_is_not_failsafe)
{
    // Локальный признак без земли: радиолинк пульта жив, но каналы не наши
    // (Model Match mismatch) -> STANDBY, не failsafe.
    Monitor mon;
    Inputs in;
    in.rc_ok = false;
    in.model_match = false;
    for (int i = 0; i < 50; ++i) {
        CHECK(mon.update(in) == Action::None);
    }
    CHECK(mon.role() == Role::Standby);
}

TEST(switch_away_back_to_active_then_rc_loss_kills)
{
    Monitor mon;
    Inputs away;
    away.rc_ok = false;
    away.model_match = false;
    CHECK(mon.update(away) == Action::None);
    CHECK(mon.role() == Role::Standby);

    // Пилот вернулся: каналы наши -> снова ACTIVE.
    CHECK(mon.update(Inputs{}) == Action::None);
    CHECK(mon.role() == Role::Active);

    // Потеря RC в ACTIVE — Kill.
    Inputs in;
    in.rc_ok = false;
    CHECK(mon.update(in) == Action::Kill);
}

TEST(switch_away_needs_live_radio)
{
    // Без радиолинка признак switch-away недоступен («проверить на стенде:
    // продолжает ли RX слать link-stats/RADIO_STATUS при mismatch»).
    // Консервативно: мёртвое радио + тишина RC — это потеря RC -> Kill.
    Monitor mon;
    Inputs in;
    in.rc_ok = false;
    in.radio_ok = false;
    in.model_match = false;
    CHECK(mon.update(in) == Action::Kill);
    CHECK(mon.role() == Role::Active);
}

TEST(standby_keeps_independent_failsafes)
{
    // STANDBY отменяет только RC-Kill; UWB/батарея — независимые failsafe.
    Monitor mon;
    mon.set_role(Role::Standby);
    Inputs in;
    in.rc_ok = false;
    in.battery_ok = false;
    CHECK(mon.update(in) == Action::Hold);
}

int main()
{
    return testfw::run_all();
}
