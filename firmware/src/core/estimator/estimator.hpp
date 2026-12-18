#pragma once

#include <cstdint>

namespace blimp::estimator {

// Сэмпл IMU одного тика. Оси: x — вперёд, y — вправо, z — вниз (согласовать с board!).
struct ImuSample {
    float gyro_rps[3] = {0.0f, 0.0f, 0.0f};   // rad/s
    float accel_mps2[3] = {0.0f, 0.0f, 0.0f}; // м/с²
    uint32_t t_us = 0;
};

// UWB-позиция от бортового моста (ESP → FC, MAVLink-сообщение диалекта).
// Локальные координаты зала, метры.
struct UwbSample {
    float x_m = 0.0f;
    float y_m = 0.0f;
    float z_m = 0.0f;
    uint16_t age_ms = 0;  // возраст данных на момент отправки мостом
    bool valid = false;   // есть ли валидный UWB-фикс
};

struct Attitude {
    float roll_rad = 0.0f;
    float pitch_rad = 0.0f;
    float yaw_rad = 0.0f;
};

// Оценка состояния борта в локальных координатах зала.
struct State {
    float position_m[3] = {0.0f, 0.0f, 0.0f};
    float velocity_mps[3] = {0.0f, 0.0f, 0.0f};
    Attitude attitude;
    bool uwb_valid = false;
};

// Параметры оценщика. Все значения по умолчанию подобраны под наш медленный
// аппарат (запас устойчивости большой, динамика вялая) и уточняются на стенде.
struct Params {
    // Комплементарная коррекция roll/pitch по акселерометру: доля доверия
    // акселю за один вызов predict() при номинальной частоте суперцикла.
    float acc_corr_gain = 0.02f;
    // Гейт акселя: коррекция применяется только когда || |a| - g | < gate
    // (т.е. когда |a| близко к g — нет манёвра/вибрации).
    float accel_gate_mps2 = 2.0f;
    // Альфа-фильтр позиции UWB: position += alpha * (p_uwb - position).
    float uwb_pos_alpha = 0.3f;
    // Сглаживание производной позиции для оценки скорости (тот же вид фильтра).
    float uwb_vel_alpha = 0.2f;
    // Таймаут свежести UWB: при age_ms сэмпла > таймаута либо без валидных
    // сэмплов дольше таймаута state.uwb_valid сбрасывается.
    uint32_t uwb_timeout_ms = 300U;
    // Гравитация для гейта и статической модели акселя, м/с².
    float gravity_mps2 = 9.80665f;
};

// Калибровка смещения гиро на неподвижной плате (обычно — старт борта).
// Пока плата стоит (|ω| мал, |a| ≈ g), усредняет гиро; любое нарушение
// условия сбрасывает окно. Результат — bias (рад/с): вычитайте из сэмпла
// перед estimator::predict, иначе yaw заметно дрейфует (на ICM42688-P
// измерено ~0.5°/s без калибровки).
class GyroBiasCalibrator {
public:
    // Подаёт сэмпл; true — калибровка завершена (bias готов).
    bool feed(const ImuSample &imu, float dt_s);
    // Готовность и применение: вычитает bias из гиро сэмпла.
    bool ready() const { return ready_; }
    void apply(ImuSample &imu) const;
    const float *bias_rps() const { return bias_; }

private:
    float sum_[3] = {0.0f, 0.0f, 0.0f};
    float bias_[3] = {0.0f, 0.0f, 0.0f};
    float window_s_ = 0.0f;
    bool ready_ = false;
};

// Оценка состояния: IMU (ориентация) + UWB от моста (позиция).
//
// Представление ориентации — УГЛЫ ЭЙЛЕРА (roll/pitch/yaw, порядок ZYX /
// yaw-pitch-roll). Обоснование: аппарат медленный, дирижабль с большим
// запасом статической устойчивости, углы крена/тангажа в эксплуатации малы
// (единицы-десятки градусов), перевороты через крен/тангаж исключены —
// следовательно вырождение (gimbal lock) вне рабочего диапазона, а линейная
// кинематика Эйлера (простое интегрирование угловых скоростей без членов
// связки tan(pitch)) для наших угловых скоростей точна в пределах шума
// датчиков. Кватернион (см. историю git-планов) остаётся вариантом на будущее,
// если появится аэродинамика с большими углами: он требует нормализации и
// усложняет отладку, что для текущего этапа не оправдано.
//
// yaw — чистое интегрирование гироскопа (компаса нет).
class Estimator {
public:
    explicit Estimator(const Params &params = Params{}) : params_(params) {}

    void reset();
    void predict(const ImuSample &imu, float dt_s);
    void update_uwb(const UwbSample &p, float dt_s);

    const State &state() const { return state_; }
    const Params &params() const { return params_; }

private:
    State state_ = {};
    Params params_ = {};
    // Время с последнего принятого (валидного и свежего) UWB-сэмпла, с.
    float uwb_stale_s_ = 0.0f;
};

}  // namespace blimp::estimator
