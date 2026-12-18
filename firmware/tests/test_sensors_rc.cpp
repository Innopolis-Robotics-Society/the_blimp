// Тесты свойств модели RC сима (software-plan.md §3.2): чистый проход ручек,
// частота кадров, статистика шума, дребезг (ограниченный и редкий), потеря
// кадра с заданной вероятностью и детектируемый признак потери RC
// (link_ok -> failsafe::Inputs::rc_ok).
//
// Модель компилируется в этот translation unit напрямую: по AGENTS.md в
// tests/CMakeLists.txt допустима лишь одна строка регистрации теста, поэтому
// implementation-файл подключается здесь (образец — test_physics.cpp).

#include "../sim/sensors/rc_model.hpp"
#include "../sim/sensors/rc_model.cpp"

#include "core/failsafe/failsafe.hpp"
#include "test_framework.hpp"

#include <cmath>

namespace {

using blimp::sim::RcModel;
using blimp::sim::RcModelParams;
using blimp::sim::RcTruth;
using RcChannels = blimp::rc::RcChannels;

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

// Ожидаемая ширина импульса из norm (как в rc::decode_rc_channels).
uint16_t expected_us(float norm)
{
    const double us = std::round(1500.0 + static_cast<double>(norm) * 512.0);
    return us < 988.0 ? 988U : (us > 2012.0 ? 2012U : static_cast<uint16_t>(us));
}

}  // namespace

// 1. Чистый проход: без шума/дребезга/потерь ручки доходят точно (norm и us),
//    линк жив, кадры идут с частотой rate_hz.
TEST(rc_clean_passthrough)
{
    RcModelParams p;
    p.seed = 1;
    p.rate_hz = 50.0;
    RcModel m(p);

    float inputs[RcChannels::kCount];
    for (size_t i = 0; i < RcChannels::kCount; ++i) {
        inputs[i] = static_cast<float>(static_cast<double>(i) - 8.0) / 8.0f;  // -1..0.875
    }
    m.set_inputs(inputs);

    long frames = 0;
    for (int i = 1; i <= 2000; ++i) {  // 2 с
        if (m.update(kDt)) {
            ++frames;
            CHECK(m.link_ok());
            for (size_t ch = 0; ch < RcChannels::kCount; ++ch) {
                CHECK(m.frame().norm[ch] == inputs[ch]);  // бит-в-бит
                CHECK(m.frame().us[ch] == expected_us(inputs[ch]));
            }
        }
    }
    CHECK(frames == 100);  // 50 Гц * 2 с
    CHECK(m.link_ok());
}

// 2. Частота кадров: кадры строго с периодом 1/rate_hz, между кадрами тишина.
TEST(rc_frame_rate)
{
    RcModelParams p;
    p.seed = 2;
    p.rate_hz = 50.0;
    RcModel m(p);

    long frames = 0;
    double prev_t = -1.0;
    for (int i = 1; i <= 10000; ++i) {  // 10 с
        if (m.update(kDt)) {
            ++frames;
            if (prev_t >= 0.0) {
                CHECK_NEAR(m.sim_time_s() - prev_t, 0.02, 1e-6);
            }
            prev_t = m.sim_time_s();
        }
    }
    CHECK(frames == 500);  // 50 Гц * 10 с
}

// 3. Статистика шума канала: среднее ~0 и СКО ~настроенному на длинной выборке.
TEST(rc_noise_statistics_within_bounds)
{
    const double sigma = 0.05;  // norm-единицы
    RcModelParams p;
    p.seed = 4242;
    p.rate_hz = 100.0;
    p.noise_std = sigma;
    RcModel m(p);

    float inputs[RcChannels::kCount] = {0.0f};
    m.set_inputs(inputs);

    Stats s;
    for (long i = 1; i <= 20000; ++i) {
        if (m.update(0.01)) {
            s.add(m.frame().norm[0]);
        }
    }
    CHECK(s.n == 20000);
    CHECK(std::fabs(s.mean()) <= 0.05 * sigma);
    CHECK(std::fabs(s.std() - sigma) <= 0.10 * sigma);
}

// 4. Дребезг: отклонение канала ограничено амплитудой и случается с заданной
//    вероятностью на канал за кадр (шум выключен).
TEST(rc_bounce_bounded_and_probable)
{
    const double amp = 0.3;
    RcModelParams p;
    p.seed = 777;
    p.rate_hz = 100.0;
    p.bounce_probability = 0.05;
    p.bounce_amplitude = amp;
    RcModel m(p);

    float inputs[RcChannels::kCount];
    for (size_t i = 0; i < RcChannels::kCount; ++i) {
        inputs[i] = 0.2f;  // вдали от краёв диапазона — нет насыщения
    }
    m.set_inputs(inputs);

    long glitched = 0;
    const double base = static_cast<double>(inputs[0]);  // эталон — как в float
    const long kFrames = 20000;
    for (long i = 1; i <= kFrames; ++i) {
        if (m.update(0.01)) {
            for (size_t ch = 0; ch < RcChannels::kCount; ++ch) {
                const double d = std::fabs(static_cast<double>(m.frame().norm[ch]) - base);
                CHECK(d <= amp + 1e-6);  // амплитуда — потолок отклонения
                if (d > 1e-6) {
                    CHECK_NEAR(d, amp, 1e-6);  // дребезг — ровно ±амплитуда
                    ++glitched;
                }
            }
        }
    }
    // Ожидание: p * 16 каналов * kFrames; границы ±800 (~6.5 стандартных ошибки).
    const double expected = p.bounce_probability * 16.0 * static_cast<double>(kFrames);
    CHECK(std::fabs(static_cast<double>(glitched) - expected) <= 800.0);
}

// 5. Потеря кадра: доля потерь ~ loss_probability, при потере — признак
//    потери RC (link_ok == false) до следующего принятого кадра.
TEST(rc_loss_rate_and_link_flag)
{
    RcModelParams p;
    p.seed = 31337;
    p.rate_hz = 100.0;
    p.loss_probability = 0.2;
    RcModel m(p);

    float inputs[RcChannels::kCount] = {0.0f};
    m.set_inputs(inputs);

    long lost = 0;
    const long kFrames = 20000;
    for (long i = 1; i <= kFrames; ++i) {
        if (m.update(0.01)) {
            CHECK(m.link_ok());  // кадр принят -> линк жив
        } else {
            ++lost;
            CHECK(!m.link_ok());  // кадр потерян -> признак потери RC
        }
    }
    const double freq = static_cast<double>(lost) / static_cast<double>(kFrames);
    CHECK(std::fabs(freq - p.loss_probability) <= 0.02);
}

// 5b. Признак потери RC держится между кадрами и восстанавливается после
//     принятого кадра.
TEST(rc_link_flag_persists_until_next_frame)
{
    RcModelParams p;
    p.seed = 9;
    p.rate_hz = 50.0;  // кадр каждые 20 мс
    p.loss_probability = 1.0;  // сначала все кадры теряются
    RcModel m(p);

    float inputs[RcChannels::kCount] = {0.0f};
    m.set_inputs(inputs);

    // 100 мс: пять попыток кадров, все потеряны; между ними link_ok держится.
    for (int i = 1; i <= 100; ++i) {
        m.update(kDt);
        CHECK(!m.link_ok());
    }

    // Линк восстановился — и после кадра, и в паузах до следующего.
    p.loss_probability = 0.0;
    RcModel m2(p);
    m2.set_inputs(inputs);
    bool got_frame = false;
    for (int i = 1; i <= 100; ++i) {
        m2.update(kDt);
        if (m2.sim_time_s() >= 0.02) {
            got_frame = true;
            CHECK(m2.link_ok());
        }
    }
    CHECK(got_frame);
}

// 6. Потеря RC детектируется ядром: link_ok модели подаётся в
//    failsafe::Inputs::rc_ok — при потере Monitor даёт Kill, при живом
//    линке — штатная работа.
TEST(rc_loss_detected_by_failsafe)
{
    float inputs[RcChannels::kCount] = {0.0f};

    // Здоровый линк: кадры идут, потерь нет.
    RcModelParams good;
    good.seed = 5;
    good.rate_hz = 100.0;
    RcModel ok_model(good);
    ok_model.set_inputs(inputs);
    blimp::failsafe::Monitor monitor_ok;
    for (int i = 1; i <= 100; ++i) {
        CHECK(ok_model.update(0.01));
        blimp::failsafe::Inputs in;
        in.rc_ok = ok_model.link_ok();
        CHECK(monitor_ok.update(in) == blimp::failsafe::Action::None);
    }

    // Потерянный линк: кадр потерян -> rc_ok false -> Kill.
    RcModelParams bad = good;
    bad.loss_probability = 1.0;
    RcModel lost_model(bad);
    lost_model.set_inputs(inputs);
    blimp::failsafe::Monitor monitor_lost;
    bool kill_seen = false;
    for (int i = 1; i <= 100; ++i) {
        CHECK(!lost_model.update(0.01));
        blimp::failsafe::Inputs in;
        in.rc_ok = lost_model.link_ok();
        if (monitor_lost.update(in) == blimp::failsafe::Action::Kill) {
            kill_seen = true;
        }
    }
    CHECK(kill_seen);
}

int main()
{
    return testfw::run_all();
}
