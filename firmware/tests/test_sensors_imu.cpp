// Тесты свойств модели IMU сима (software-plan.md §3.2): статистика шума
// в границах, смещение + медленный дрейф, насыщение диапазонов,
// детерминированность по seed, частота сэмплов, адаптер drivers::Imu.
//
// Модель компилируется в этот translation unit напрямую: по AGENTS.md в
// tests/CMakeLists.txt допустима лишь одна строка регистрации теста, поэтому
// implementation-файл подключается здесь (образец — test_physics.cpp).

#include "../sim/sensors/imu_model.hpp"
#include "../sim/sensors/imu_model.cpp"
#include "../sim/sensors/sim_imu_driver.hpp"

#include "test_framework.hpp"

#include <cmath>

namespace {

using blimp::sim::ImuModel;
using blimp::sim::ImuModelParams;
using blimp::sim::ImuTruth;

constexpr double kDt = 0.001;  // фиксированный шаг, 1 мс

// Накопление статистики по выборке.
struct Stats {
    double sum = 0.0;
    double sum2 = 0.0;
    long n = 0;

    void add(double v)
    {
        sum += v;
        sum2 += v * v;
        ++n;
    }
    double mean() const { return n > 0 ? sum / static_cast<double>(n) : 0.0; }
    double std() const
    {
        if (n < 2) {
            return 0.0;
        }
        const double m = mean();
        return std::sqrt(sum2 / static_cast<double>(n) - m * m);
    }
};

// Модель с шумом гиро/акселя, без смещения и дрейфа.
ImuModelParams noise_only_params(double gyro_std, double accel_std, uint64_t seed)
{
    ImuModelParams p;
    p.seed = seed;
    p.rate_hz = 1.0 / kDt;
    p.gyro_noise_std_rps = gyro_std;
    p.accel_noise_std_mps2 = accel_std;
    p.gyro_range_rps = 0.0;   // без ограничения диапазона
    p.accel_range_mps2 = 0.0;
    return p;
}

}  // namespace

// 1. Статистика шума: на длинной выборке среднее ~0 и СКО ~настроенному —
//    шум белый гауссов, без смещений и насыщения.
TEST(imu_noise_statistics_within_bounds)
{
    const double g_std = 0.01;   // рад/с
    const double a_std = 0.08;   // м/с²
    ImuModel m(noise_only_params(g_std, a_std, 0xC0FFEE));

    Stats g[3], a[3];
    const long kSamples = 20000;
    long produced = 0;
    for (long i = 0; i < kSamples; ++i) {
        if (m.update(kDt)) {
            ++produced;
            for (int ax = 0; ax < 3; ++ax) {
                g[ax].add(m.sample().gyro_rps[ax]);
                a[ax].add(m.sample().accel_mps2[ax]);
            }
        }
    }
    CHECK(produced == kSamples);

    for (int ax = 0; ax < 3; ++ax) {
        // |mean| <= 5 * СКО_среднего (5/sqrt(N) ~ 3.5% от СКО шума).
        CHECK(std::fabs(g[ax].mean()) <= 0.05 * g_std);
        CHECK(std::fabs(a[ax].mean()) <= 0.05 * a_std);
        // СКО в границах ±10% от настроенного (20 стандартных ошибок СКО).
        CHECK(std::fabs(g[ax].std() - g_std) <= 0.10 * g_std);
        CHECK(std::fabs(a[ax].std() - a_std) <= 0.10 * a_std);
    }
}

// 2. Константное смещение: выход = истина + bias точно (шум выключен).
TEST(imu_constant_bias_added_to_truth)
{
    ImuModelParams p = noise_only_params(0.0, 0.0, 7);
    p.gyro_bias_rps[0] = 0.01;
    p.gyro_bias_rps[1] = -0.02;
    p.gyro_bias_rps[2] = 0.03;
    p.accel_bias_mps2[0] = -0.2;
    p.accel_bias_mps2[1] = 0.4;
    p.accel_bias_mps2[2] = 0.05;
    ImuModel m(p);

    ImuTruth t;
    t.gyro_rps[0] = 0.5;
    t.gyro_rps[1] = -0.3;
    t.gyro_rps[2] = 0.2;
    t.accel_mps2[0] = 1.0;
    t.accel_mps2[1] = -2.0;
    t.accel_mps2[2] = 9.80665;
    m.set_truth(t);

    for (int i = 0; i < 100; ++i) {
        CHECK(m.update(kDt));
        CHECK_NEAR(m.sample().gyro_rps[0], 0.51, 1e-6);
        CHECK_NEAR(m.sample().gyro_rps[1], -0.32, 1e-6);
        CHECK_NEAR(m.sample().gyro_rps[2], 0.23, 1e-6);
        CHECK_NEAR(m.sample().accel_mps2[0], 0.8, 1e-5);
        CHECK_NEAR(m.sample().accel_mps2[1], -1.6, 1e-5);
        CHECK_NEAR(m.sample().accel_mps2[2], 9.85665, 1e-5);
    }
}

// 3. Медленный дрейф: случайное блуждание смещения — меняется медленно
//    (приращение за шаг <= 6 * drift_std * sqrt(dt)), суммарный размах за T
//    ограничен ~4 * drift_std * sqrt(T).
TEST(imu_drift_is_slow_random_walk)
{
    const double drift_std = 0.001;  // рад/с на sqrt(с)
    ImuModelParams p = noise_only_params(0.0, 0.0, 1234);
    p.gyro_drift_std_rps = drift_std;
    ImuModel m(p);

    double bias[3] = {0.0, 0.0, 0.0};
    double prev[3] = {0.0, 0.0, 0.0};
    m.gyro_bias(prev);
    double movement = 0.0;

    const long kSteps = 100000;  // 100 с
    double max_step = 0.0;
    for (long i = 0; i < kSteps; ++i) {
        m.update(kDt);
        m.gyro_bias(bias);
        for (int ax = 0; ax < 3; ++ax) {
            const double d = std::fabs(bias[ax] - prev[ax]);
            movement += d;
            if (d > max_step) {
                max_step = d;
            }
        }
        for (int ax = 0; ax < 3; ++ax) {
            prev[ax] = bias[ax];
        }
    }

    // Шаг дрейфа мал: |Δ| за 1 мс <= 6 * drift_std * sqrt(dt).
    CHECK(max_step <= 6.0 * drift_std * std::sqrt(kDt));

    const double kHorizonS = kSteps * kDt;
    for (int ax = 0; ax < 3; ++ax) {
        // Размах за 100 с ограничен 4 * drift_std * sqrt(T) (4-сигма).
        CHECK(std::fabs(bias[ax]) <= 4.0 * drift_std * std::sqrt(kHorizonS));
    }
    // Дрейф реально двигает смещение (не стоит на месте).
    CHECK(movement > 0.001);
}

// 4. Диапазоны: значения истины за пределами диапазона насыщаются (clamp).
TEST(imu_range_saturation)
{
    ImuModelParams p = noise_only_params(0.0, 0.0, 5);
    p.gyro_range_rps = 2.0;
    p.accel_range_mps2 = 5.0;
    ImuModel m(p);

    ImuTruth t;
    t.gyro_rps[0] = 3.0;
    t.gyro_rps[1] = -2.5;
    t.gyro_rps[2] = 1.0;
    t.accel_mps2[0] = 6.0;
    t.accel_mps2[1] = -7.0;
    t.accel_mps2[2] = 3.0;
    m.set_truth(t);

    CHECK(m.update(kDt));
    CHECK_NEAR(m.sample().gyro_rps[0], 2.0, 1e-9);
    CHECK_NEAR(m.sample().gyro_rps[1], -2.0, 1e-9);
    CHECK_NEAR(m.sample().gyro_rps[2], 1.0, 1e-9);
    CHECK_NEAR(m.sample().accel_mps2[0], 5.0, 1e-9);
    CHECK_NEAR(m.sample().accel_mps2[1], -5.0, 1e-9);
    CHECK_NEAR(m.sample().accel_mps2[2], 3.0, 1e-9);
}

// 5. Детерминированность: одинаковый seed — бит-в-бит одинаковые потоки,
//    другой seed — другой поток.
TEST(imu_deterministic_per_seed)
{
    ImuModelParams p = noise_only_params(0.01, 0.08, 99);
    p.gyro_bias_rps[0] = 0.005;
    p.gyro_drift_std_rps = 0.0005;
    ImuModel a(p);
    ImuModel b(p);

    ImuModelParams p_other = p;
    p_other.seed = 100;
    ImuModel c(p_other);

    ImuTruth t;
    t.gyro_rps[2] = 0.1;
    t.accel_mps2[2] = 9.80665;
    a.set_truth(t);
    b.set_truth(t);
    c.set_truth(t);

    bool differs = false;
    for (int i = 0; i < 1000; ++i) {
        CHECK(a.update(kDt) == b.update(kDt));
        const blimp::estimator::ImuSample &sa = a.sample();
        const blimp::estimator::ImuSample &sb = b.sample();
        for (int ax = 0; ax < 3; ++ax) {
            CHECK(sa.gyro_rps[ax] == sb.gyro_rps[ax]);    // бит-в-бит
            CHECK(sa.accel_mps2[ax] == sb.accel_mps2[ax]);
        }
        CHECK(sa.t_us == sb.t_us);

        c.update(kDt);
        const blimp::estimator::ImuSample &sc = c.sample();
        for (int ax = 0; ax < 3; ++ax) {
            if (sc.gyro_rps[ax] != sa.gyro_rps[ax] || sc.accel_mps2[ax] != sa.accel_mps2[ax]) {
                differs = true;
            }
        }
    }
    CHECK(differs);  // другой seed даёт другой поток
}

// 6. Частота сэмплов: rate_hz соблюдается, t_us соответствует времени сима.
TEST(imu_sample_rate_and_clock)
{
    ImuModelParams p = noise_only_params(0.0, 0.0, 3);
    p.rate_hz = 200.0;  // сэмпл каждые 5 мс
    ImuModel m(p);

    long count = 0;
    uint32_t prev_t_us = 0;
    bool first = true;
    for (int i = 0; i < 1000; ++i) {  // 1 с
        if (m.update(kDt)) {
            ++count;
            const uint32_t t_us = m.sample().t_us;
            // Сэмпл k выдаётся на момент (k + 1) / rate_hz: равные интервалы.
            CHECK(t_us >= prev_t_us);
            if (!first) {
                CHECK_NEAR(static_cast<double>(t_us - prev_t_us), 5000.0, 1.0);
            }
            first = false;
            prev_t_us = t_us;
        }
    }
    // 200 Гц * 1 с.
    CHECK(count == 200);
    CHECK_NEAR(static_cast<double>(prev_t_us), 1000000.0, 1.0);
}

// 7. Адаптер под интерфейс драйвера: SimImu отдаёт сэмпл один раз на выдачу
//    модели, между выдачами — false (как настоящий drivers::Imu).
TEST(imu_driver_adapter_matches_interface)
{
    ImuModelParams p = noise_only_params(0.0, 0.0, 11);
    p.rate_hz = 100.0;  // сэмпл каждые 10 мс
    ImuModel model(p);
    blimp::sim::SimImu imu(model);

    blimp::estimator::ImuSample s;
    CHECK(!imu.sample(s));  // свежего сэмпла ещё нет

    ImuTruth t;
    t.gyro_rps[0] = 0.25;
    t.accel_mps2[2] = 9.80665;

    long fresh = 0;
    for (int i = 0; i < 100; ++i) {  // 0.1 с
        if (imu.step(t, kDt)) {
            ++fresh;
            CHECK(imu.sample(s));   // сэмпл забирается один раз
            CHECK(!imu.sample(s));  // повторно — пусто
            CHECK_NEAR(s.gyro_rps[0], 0.25, 1e-6);
            CHECK_NEAR(s.accel_mps2[2], 9.80665, 1e-5);
        } else {
            CHECK(!imu.sample(s));
        }
    }
    CHECK(fresh == 10);  // 100 Гц * 0.1 с
}

int main()
{
    return testfw::run_all();
}
