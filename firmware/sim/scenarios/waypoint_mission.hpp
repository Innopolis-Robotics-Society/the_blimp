#pragma once

// «Миссия из точек» (B4, issue #18): последовательность путепoint-ов,
// переключающая setpoint'ы position hold по достижении текущей точки.
//
// ДОПУЩЕНИЕ (зафиксировано в handoff): полный MISSION-протокол (MISSION_COUNT
// / MISSION_ITEM / загрузка из браузера) — задача D3/#28 и здесь НЕ делается.
// Миссия = заранее заданный список точек + логика «достиг → следующая».
//
// Чистый C++ без аллокаций: список точек фиксированной ёмкости.

#include <cmath>
#include <cstddef>

namespace blimp::sim::scenario {

// Точка миссии в локальных координатах зала, метры.
struct Waypoint {
    float x_m = 0.0f;
    float y_m = 0.0f;
    float z_m = 0.0f;
};

// Последовательность путепoint-ов. Поток сценария на каждый тик:
//   if (!mission.done()) {
//       input.position_hold = true;
//       const Waypoint *wp = mission.current();
//       input.target_m = {wp->x_m, wp->y_m, wp->z_m};
//   }
//   vehicle.step(input, dt);
//   mission.advance_if_reached(vehicle.estimate().position_m, tol_m);
class WaypointMission {
public:
    static constexpr size_t kMaxWaypoints = 8;

    // false — список полон (точка не добавлена).
    bool add(const Waypoint &wp)
    {
        if (count_ >= kMaxWaypoints) {
            return false;
        }
        wps_[count_++] = wp;
        return true;
    }

    // Начать миссию с первой точки (повторный прогон сценария).
    void reset() { index_ = 0; }

    size_t size() const { return count_; }
    size_t index() const { return index_; }
    bool done() const { return index_ >= count_; }

    // Текущая точка; nullptr — миссия пройдена.
    const Waypoint *current() const
    {
        return done() ? nullptr : &wps_[index_];
    }

    // Достигнута ли текущая точка (расстояние по всем осям <= tol_m)?
    bool reached(const float position_m[3], float tol_m) const
    {
        const Waypoint *wp = current();
        if (wp == nullptr) {
            return false;
        }
        const float dx = wp->x_m - position_m[0];
        const float dy = wp->y_m - position_m[1];
        const float dz = wp->z_m - position_m[2];
        return dx * dx + dy * dy + dz * dz <= tol_m * tol_m;
    }

    // Если текущая точка достигнута — переключает на следующую.
    // true — точка засчитана и задание переключено.
    bool advance_if_reached(const float position_m[3], float tol_m)
    {
        if (!reached(position_m, tol_m)) {
            return false;
        }
        ++index_;
        return true;
    }

private:
    Waypoint wps_[kMaxWaypoints] = {};
    size_t count_ = 0;
    size_t index_ = 0;
};

}  // namespace blimp::sim::scenario
