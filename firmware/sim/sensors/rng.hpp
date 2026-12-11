#pragma once

#include <cmath>
#include <cstdint>

// Детерминированный ГПСЧ для моделей сенсоров сима (sim/sensors).
//
// xorshift64* с явным seed: никакого rand()/<random> — прогон с одним и тем же
// seed всегда даёт один и тот же поток чисел (воспроизводимость сценариев).
// Нормальное распределение — Box–Muller (полярный метод Марсальи) с кэшем
// второго значения; поток детерминирован тем же seed.
//
// Чистый C++, без HAL/ОС, без аллокаций.

namespace blimp::sim {

class Rng {
public:
    // seed == 0 заменяется на константу: xorshift требует ненулевого состояния.
    explicit Rng(uint64_t seed = kDefaultSeed) : state_(seed != 0 ? seed : kDefaultSeed) {}

    // Следующее 64-битное число потока (xorshift64*).
    uint64_t next_u64()
    {
        uint64_t x = state_;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        state_ = x;
        return x * 0x2545F4914F6CDD1DULL;
    }

    // Равномерное [0, 1).
    double uniform()
    {
        // 53 верхних бита -> мантисса double.
        return static_cast<double>(next_u64() >> 11) * 0x1.0p-53;
    }

    // Стандартная нормальная N(0, 1) (Box–Muller, полярный метод).
    double gaussian()
    {
        if (has_spare_) {
            has_spare_ = false;
            return spare_;
        }
        double u = 0.0, v = 0.0, s = 0.0;
        do {
            u = 2.0 * uniform() - 1.0;
            v = 2.0 * uniform() - 1.0;
            s = u * u + v * v;
        } while (s >= 1.0 || s == 0.0);
        const double mul = std::sqrt(-2.0 * std::log(s) / s);
        spare_ = v * mul;
        has_spare_ = true;
        return u * mul;
    }

private:
    static constexpr uint64_t kDefaultSeed = 0x9E3779B97F4A7C15ULL;

    uint64_t state_;
    double spare_ = 0.0;
    bool has_spare_ = false;
};

}  // namespace blimp::sim
