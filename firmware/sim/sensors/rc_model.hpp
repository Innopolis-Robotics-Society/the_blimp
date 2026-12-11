#pragma once

#include "core/rc/crsf.hpp"
#include "rng.hpp"

#include <cstdint>

// Модель RC сима: каналы с шумом, дребезгом и потерей кадра
// (loss -> признак потери RC). См. backlog/software-plan.md §3.2.
//
// Истина (ручки пульта/сценария) подаётся через set_inputs() в нормализованных
// [-1, 1] (как rc::RcChannels::norm). Модель выдаёт кадры rc::RcChannels
// (формат декодированного CRSF-кадра: norm + us) с частотой rate_hz:
//   * шум — белый гауссов, СКО noise_std в norm-единицах;
//   * дребезг — с вероятностью bounce_probability на канал за кадр значение
//     канала на один кадр отклоняется на ±bounce_amplitude (дребезг ручки);
//   * потеря кадра — с вероятностью loss_probability кадр не доставляется,
//     link_ok() становится false (признак потери RC) до следующего принятого
//     кадра.
//
// Выход ограничен диапазоном канала (norm [-1, 1], us [988..2012], отображение
// как в rc::decode_rc_channels). Детерминированно: ГПСЧ только с явным seed,
// без wall-clock. Ограничение: на один вызов update() — не более одного кадра
// (dt не должен превышать 1 / rate_hz).

namespace blimp::sim {

// Ручки пульта/сценария на текущий момент сима.
struct RcTruth {
    float norm[rc::RcChannels::kCount] = {0.0f};
};

struct RcModelParams {
    uint64_t seed = 1;

    double rate_hz = 50.0;  // частота кадров (CRSF: 50-150 Гц)

    // Шум канала (белый гауссов), СКО в norm-единицах.
    double noise_std = 0.0;

    // Дребезг: вероятность на канал за кадр и амплитуда отклонения (norm).
    double bounce_probability = 0.0;
    double bounce_amplitude = 0.0;

    // Потеря кадра: вероятность на кадр (0..1).
    double loss_probability = 0.0;
};

class RcModel {
public:
    explicit RcModel(const RcModelParams &p = RcModelParams{});

    // Ручки пульта на текущий момент сима (до update()).
    void set_inputs(const float norm[rc::RcChannels::kCount]);

    // Тик модели: по расписанию выдаёт кадр. true — кадр доставлен (frame()).
    // false — кадра нет (нет расписания либо кадр потерян, link_ok() == false).
    bool update(double dt_s);

    const rc::RcChannels &frame() const { return frame_; }

    // Признак живого RC-линка: false — потеря RC (нет принятых кадров либо
    // кадр потерян до следующего принятого). Подходит для
    // failsafe::Inputs::rc_ok.
    bool link_ok() const { return link_ok_; }

    double sim_time_s() const { return time_s_; }

private:
    RcModelParams params_;
    Rng rng_;
    RcTruth truth_;
    rc::RcChannels frame_ = {};
    double time_s_ = 0.0;
    uint64_t frame_index_ = 0;  // сколько кадров выдано (для расписания)
    bool link_ok_ = false;  // до первого принятого кадра линк не подтверждён
};

}  // namespace blimp::sim
