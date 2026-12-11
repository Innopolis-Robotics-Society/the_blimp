// Тесты свойств модели UWB сима (software-plan.md §3.2): статистика шума,
// пропадания фикса (dropouts) с заданной вероятностью, соблюдение задержки
// доставки (кольцевой буфер), частота измерений.
//
// Модель компилируется в этот translation unit напрямую: по AGENTS.md в
// tests/CMakeLists.txt допустима лишь одна строка регистрации теста, поэтому
// implementation-файл подключается здесь (образец — test_physics.cpp).

#include "../sim/sensors/uwb_model.hpp"
#include "../sim/sensors/uwb_model.cpp"

#include "test_framework.hpp"

#include <cmath>

namespace {

using blimp::sim::UwbModel;
using blimp::sim::UwbModelParams;
using blimp::sim::UwbTruth;

constexpr double kDt = 0.001;  // фиксированный шаг, 1 мс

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

}  // namespace

// 1. Статистика шума позиции: на длинной выборке среднее ~0 и СКО ~настроенному
//    по каждому оси.
TEST(uwb_noise_statistics_within_bounds)
{
    UwbModelParams p;
    p.seed = 0xBEE;
    p.rate_hz = 100.0;
    p.noise_std_m[0] = 0.02;
    p.noise_std_m[1] = 0.03;
    p.noise_std_m[2] = 0.05;
    UwbModel m(p);

    Stats s[3];
    const long kSamples = 20000;
    long produced = 0;
    for (long i = 0; i < kSamples; ++i) {  // dt == период -> измерение каждый тик
        if (m.update(0.01)) {
            ++produced;
            CHECK(m.sample().valid);
            s[0].add(m.sample().x_m);
            s[1].add(m.sample().y_m);
            s[2].add(m.sample().z_m);
        }
    }
    CHECK(produced == kSamples);

    for (int ax = 0; ax < 3; ++ax) {
        const double sigma = p.noise_std_m[ax];
        CHECK(std::fabs(s[ax].mean()) <= 0.05 * sigma);
        CHECK(std::fabs(s[ax].std() - sigma) <= 0.10 * sigma);
    }
}

// 2. Пропадания фикса: доля невалидных измерений ~ dropout_probability на
//    длинной выборке; при пропадании «фикса нет» (valid == false).
TEST(uwb_dropout_probability_on_long_run)
{
    UwbModelParams p;
    p.seed = 2024;
    p.rate_hz = 100.0;
    p.dropout_probability = 0.25;
    UwbModel m(p);

    UwbTruth t;
    t.x_m = 1.0;
    m.set_truth(t);

    const long kSamples = 20000;
    long produced = 0;
    long lost = 0;
    for (long i = 0; i < kSamples; ++i) {
        if (m.update(0.01)) {
            ++produced;
            if (!m.sample().valid) {
                ++lost;
                // «Фикса нет» — координаты не выдаются.
                CHECK_NEAR(m.sample().x_m, 0.0, 1e-9);
                CHECK_NEAR(m.sample().y_m, 0.0, 1e-9);
                CHECK_NEAR(m.sample().z_m, 0.0, 1e-9);
            } else {
                // Фикс есть — истина без шума проходит точно.
                CHECK_NEAR(m.sample().x_m, 1.0, 1e-6);
            }
        }
    }
    CHECK(produced == kSamples);

    // Доля dropouts в границах ±0.02 от заданной (~6 стандартных ошибок).
    const double freq = static_cast<double>(lost) / static_cast<double>(produced);
    CHECK(std::fabs(freq - p.dropout_probability) <= 0.02);
}

// 3. Задержка доставки: измерение, снятое в момент t, доставляется на t+delay
//    (с точностью до тика); возраст данных age_ms ~ delay.
TEST(uwb_delay_delivery_respected)
{
    const double v = 2.0;  // м/с — истина x(t) = v * t
    UwbModelParams p;
    p.seed = 55;
    p.rate_hz = 100.0;
    p.delay_s = 0.25;
    UwbModel m(p);

    long delivered = 0;
    double prev_x = -1e300;
    for (int i = 1; i <= 50000; ++i) {  // 50 с
        UwbTruth t;
        t.x_m = v * m.sim_time_s();  // позиция «сейчас»
        m.set_truth(t);
        if (m.update(kDt)) {
            ++delivered;
            const double t_now = m.sim_time_s();
            // Доставлено измерение, снятое ~delay назад (в пределах тика).
            CHECK_NEAR(m.sample().x_m, v * (t_now - p.delay_s), 2.0 * v * kDt + 1e-9);
            // Возраст данных на доставке ~ delay (250 мс, в пределах тика).
            CHECK(m.sample().age_ms >= 249 && m.sample().age_ms <= 251);
            CHECK(m.sample().valid);
            // Порядок доставки — порядок съёмки (x монотонно растёт).
            CHECK(m.sample().x_m > prev_x);
            prev_x = m.sample().x_m;
        }
    }
    // rate_hz * T измерений снято; последние delay * rate_hz ещё в буфере
    // задержки (их доставка наступит позже горизонта прогона).
    CHECK(delivered == 4975);
    CHECK(m.pending() == 25);

    // На середине прогона в буфере задержки ~ delay * rate_hz измерений.
    UwbModel m2(p);
    for (int i = 1; i <= 1000; ++i) {
        m2.update(kDt);  // 1 с
    }
    CHECK(m2.pending() >= 24 && m2.pending() <= 26);
}

// 4. Частота измерений: измерения строго с периодом 1/rate_hz, между ними
//    update() ничего не доставляет.
TEST(uwb_measurement_rate)
{
    UwbModelParams p;
    p.seed = 8;
    p.rate_hz = 50.0;
    UwbModel m(p);

    long produced = 0;
    long quiet = 0;
    for (int i = 1; i <= 1000; ++i) {  // 10 с, dt = 0.01 < период 0.02
        if (m.update(0.01)) {
            ++produced;
        } else {
            ++quiet;
        }
    }
    CHECK(produced == 500);  // 50 Гц * 10 с
    CHECK(quiet == 500);
}

int main()
{
    return testfw::run_all();
}
