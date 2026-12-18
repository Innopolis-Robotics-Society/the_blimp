#include "core/mixer/mixer.hpp"

#include <cstring>

namespace blimp::mixer {
namespace {

float constrain_unit(float v)
{
    if (v > 1.0f) {
        return 1.0f;
    }
    if (v < -1.0f) {
        return -1.0f;
    }
    return v;
}

}  // namespace

void Mixer::set_matrix(const float coeff[kMotors][kAxes])
{
    std::memcpy(coeff_, coeff, sizeof(coeff_));
}

void Mixer::get_matrix(float coeff[kMotors][kAxes]) const
{
    std::memcpy(coeff, coeff_, sizeof(coeff_));
}

void Mixer::mix(const Axes &in, float out[kMotors]) const
{
    const float axes[kAxes] = {in.forward, in.roll, in.pitch, in.yaw};
    for (int m = 0; m < kMotors; ++m) {
        float v = 0.0f;
        for (int a = 0; a < kAxes; ++a) {
            v += coeff_[m][a] * axes[a];
        }
        out[m] = constrain_unit(v);
    }
}

}  // namespace blimp::mixer
