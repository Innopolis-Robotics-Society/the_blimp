// hil_replay — движок replay для HIL-сверки (tools/hil): проигрывает
// RC-программу лога стенда через ТОТ ЖЕ контур ядра/сима, что и blimp_sim:
// sim/sitl/manual_loop (RC -> control -> mixer -> моторы -> sim/physics).
//
// Это внутренний движок инструмента tools/hil (см. docs/hil-stand-logging.md):
// CSV лога читает/пишет Python (tools/hil/hillog.py), движку передаётся
// числовая программа и принимается ряд сигналов:
//
//   stdin:  строки "t_us rc_roll rc_pitch rc_forward rc_yaw rc_arm_us"
//           (t_us — целое, мкс, строго возрастающее; ручки — norm [-1..1],
//           rc_arm_us — переключатель арминга, мкс);
//   stdout: строки "t_us pos_x_m pos_y_m pos_z_m vel_x_mps vel_y_mps
//           vel_z_mps roll_rad pitch_rad yaw_rad thr_m0 thr_m1 thr_m2
//           thr_m3 armed" (по одной на каждую строку входа).
//
// Семантика (запоминание нулевого порядка, ZOH): строка i задаёт RC на
// интервале [t_i, t_{i+1}); строка вывода i — состояние на момент t_i, ДО
// применения RC строки i. Интервал интегрируется шагами не длиннее --max-dt
// (детерминированно: фиксированный dt, без RNG и wall-clock — прогон
// воспроизводим побитово).
//
// Сборку выполняет tools/hil/replay.py (см. hilreplay.build_engine):
//   c++ -std=c++20 -O2 -Wall -I<firmware/src> -I<firmware> ...
//       hil_replay.cpp <core .cpp> <sim .cpp> -o hil_replay
//
// Запуск: ./hil_replay [--max-dt S]

#include "sim/sitl/manual_loop.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

struct RcProgram {
    double roll = 0.0;
    double pitch = 0.0;
    double forward = -1.0;  // дефолт как у blimp_sim: газ вниз — тяги нет
    double yaw = 0.0;
    double arm_us = 1000.0;  // < kDisarmSwitchUs — разарминг
};

// Одна строка входа -> RC-программа; false — формат нарушен.
bool parse_input_line(const char *line, unsigned long long *t_us, RcProgram *rc)
{
    double arm_us = 0.0;
    const int n = std::sscanf(line, "%llu %lf %lf %lf %lf %lf", t_us,
                              &rc->roll, &rc->pitch, &rc->forward, &rc->yaw,
                              &arm_us);
    if (n != 6) {
        return false;
    }
    rc->arm_us = arm_us;
    return true;
}

void print_state(unsigned long long t_us, const blimp::sim::ManualLoop &loop)
{
    const auto &s = loop.state();
    const auto &att = loop.estimate().attitude;
    std::printf("%llu %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g "
                "%u %u %u %u %u\n",
                t_us, s.x_m, s.y_m, s.z_m, s.vx_mps, s.vy_mps, s.vz_mps,
                static_cast<double>(att.roll_rad),
                static_cast<double>(att.pitch_rad),
                static_cast<double>(att.yaw_rad),
                static_cast<unsigned>(loop.throttle(0)),
                static_cast<unsigned>(loop.throttle(1)),
                static_cast<unsigned>(loop.throttle(2)),
                static_cast<unsigned>(loop.throttle(3)),
                loop.armed() ? 1U : 0U);
}

void usage()
{
    std::fprintf(stderr,
                 "usage: hil_replay [--max-dt S]\n"
                 "stdin: t_us rc_roll rc_pitch rc_forward rc_yaw rc_arm_us\n");
}

}  // namespace

int main(int argc, char **argv)
{
    double max_dt_s = 0.01;  // как тик физики blimp_sim (100 Гц)
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--max-dt") == 0 && i + 1 < argc) {
            max_dt_s = std::atof(argv[++i]);
        } else {
            usage();
            return 2;
        }
    }
    if (!(max_dt_s > 0.0)) {
        std::fprintf(stderr, "hil_replay: --max-dt должен быть > 0\n");
        return 2;
    }

    blimp::sim::Physics physics;
    blimp::sim::ManualLoop loop(physics);

    char line[512];
    unsigned long long prev_t_us = 0;
    RcProgram prev_rc;
    bool have_prev = false;
    unsigned long long rows = 0;

    while (std::fgets(line, sizeof(line), stdin) != nullptr) {
        unsigned long long t_us = 0;
        RcProgram rc;
        if (!parse_input_line(line, &t_us, &rc)) {
            std::fprintf(stderr, "hil_replay: строка %llu: ожидалось "
                         "«t_us rc_roll rc_pitch rc_forward rc_yaw rc_arm_us»\n",
                         rows + 1);
            return 1;
        }
        if (have_prev && t_us <= prev_t_us) {
            std::fprintf(stderr, "hil_replay: строка %llu: t_us не растёт\n",
                         rows + 1);
            return 1;
        }

        if (have_prev) {
            // Интервал [t_prev, t_i] шагами не длиннее max_dt (детерминизм).
            const double dt_total = static_cast<double>(t_us - prev_t_us) / 1e6;
            const int steps = std::max(1, static_cast<int>(
                std::ceil(dt_total / max_dt_s)));
            const double dt = dt_total / steps;
            const auto rc_ch = blimp::sim::rc_channels_from_sticks(
                static_cast<float>(prev_rc.roll),
                static_cast<float>(prev_rc.pitch),
                static_cast<float>(prev_rc.forward),
                static_cast<float>(prev_rc.yaw),
                static_cast<uint16_t>(std::lround(prev_rc.arm_us)));
            for (int k = 0; k < steps; ++k) {
                loop.step(rc_ch, dt);
            }
        }
        print_state(t_us, loop);
        prev_t_us = t_us;
        prev_rc = rc;
        have_prev = true;
        ++rows;
    }
    if (rows == 0) {
        std::fprintf(stderr, "hil_replay: пустой вход\n");
        return 1;
    }
    return 0;
}
