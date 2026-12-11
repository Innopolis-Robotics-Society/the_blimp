// SITL — виртуальный дирижабль на хосте (скелет этапа 0).
//
// Запускает «борт»: физика + MAVLink-телеметрия по UDP — тот же протокол и
// та же топология, что у реального борта (ESP-мост -> Wi-Fi). Bridge/дашборд
// подключаются к этому endpoint'у так же, как к железу.
//
// В цикле исполняется настоящий код ядра (manual_loop): RC-каналы (стик) ->
// control (passthrough/manual) -> mixer -> моторные команды -> физика.
//
//   ./blimp_sim [--sysid N] [--port P] [--seconds S]
//                [--roll V] [--pitch V] [--forward V] [--yaw V] [--arm]
//
// Стики — нормализованные каналы пульта [-1..1] (forward: -1 = газ вниз,
// +1 = вверх; дефолт — газ вниз и разарминг: сим стоит на месте).
// См. the_blimp/backlog/software-plan.md.

#include <blimp/mavlink.h>

#include "manual_loop.hpp"
#include "physics/physics.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

namespace {

struct Options {
    int sysid = 1;
    int port = 14550;      // UDP-порт телеметрии (дефолт pymavlink/QGC)
    double seconds = 0.0;  // 0 — работать бесконечно
    // Стики пульта, нормализованные каналы [-1..1] (как в rc/crsf.hpp).
    float roll = 0.0f;
    float pitch = 0.0f;
    float forward = -1.0f;  // газ вниз — тяги нет
    float yaw = 0.0f;
    bool arm = false;       // переключатель арминга
};

Options parse_args(int argc, char **argv)
{
    Options opt;
    for (int i = 1; i < argc; ++i) {
        const char *a = argv[i];
        auto next = [&]() -> const char * {
            return (i + 1 < argc) ? argv[++i] : nullptr;
        };
        if (std::strcmp(a, "--sysid") == 0 && next()) {
            opt.sysid = std::atoi(argv[i]);
        } else if (std::strcmp(a, "--port") == 0 && next()) {
            opt.port = std::atoi(argv[i]);
        } else if (std::strcmp(a, "--seconds") == 0 && next()) {
            opt.seconds = std::atof(argv[i]);
        } else if (std::strcmp(a, "--roll") == 0 && next()) {
            opt.roll = static_cast<float>(std::atof(argv[i]));
        } else if (std::strcmp(a, "--pitch") == 0 && next()) {
            opt.pitch = static_cast<float>(std::atof(argv[i]));
        } else if (std::strcmp(a, "--forward") == 0 && next()) {
            opt.forward = static_cast<float>(std::atof(argv[i]));
        } else if (std::strcmp(a, "--yaw") == 0 && next()) {
            opt.yaw = static_cast<float>(std::atof(argv[i]));
        } else if (std::strcmp(a, "--arm") == 0) {
            opt.arm = true;
        } else {
            std::printf("Usage: %s [--sysid N] [--port P] [--seconds S] "
                        "[--roll V] [--pitch V] [--forward V] [--yaw V] [--arm]\n",
                        argv[0]);
            std::exit(1);
        }
    }
    return opt;
}

}  // namespace

int main(int argc, char **argv)
{
    const Options opt = parse_args(argc, argv);

    // UDP-endpoint телеметрии (в железе — Wi-Fi ESP-моста).
    const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        std::perror("socket");
        return 1;
    }
    sockaddr_in dst = {};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(static_cast<uint16_t>(opt.port));
    dst.sin_addr.s_addr = inet_addr("127.0.0.1");

    auto send_msg = [&](const mavlink_message_t &m) {
        uint8_t buf[MAVLINK_MAX_PACKET_LEN];
        const uint16_t n = mavlink_msg_to_send_buffer(buf, &m);
        ::sendto(sock, buf, n, 0, reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
    };

    blimp::sim::Physics physics;
    // Ручной контур «стик → моторы» на настоящем коде ядра (control/mixer/
    // motors): моторы не крутятся без арминга — как на борту.
    blimp::sim::ManualLoop loop(physics);

    // Стики — статичная инъекция каналов (RC-вход моделируется минимально).
    // Переключатель арминга: >= kArmSwitchUs — вверх, < kDisarmSwitchUs — вниз.
    const uint16_t arm_switch_us = opt.arm ? 1800 : 1000;
    const auto rc = blimp::sim::rc_channels_from_sticks(
        opt.roll, opt.pitch, opt.forward, opt.yaw, arm_switch_us);

    std::printf("blimp_sim: SysID=%d, telemetry udp://127.0.0.1:%d\n", opt.sysid, opt.port);
    std::printf("blimp_sim: sticks roll=%+.2f pitch=%+.2f forward=%+.2f yaw=%+.2f arm=%s\n",
                opt.roll, opt.pitch, opt.forward, opt.yaw, opt.arm ? "yes" : "no");

    using clock = std::chrono::steady_clock;
    const auto start = clock::now();
    auto last_tick = start;
    auto last_heartbeat = start - std::chrono::seconds(2);
    auto last_position = start;
    auto last_status = start;
    const auto tick_period = std::chrono::milliseconds(10);  // 100 Гц физики

    while (true) {
        const auto now = clock::now();
        const double elapsed = std::chrono::duration<double>(now - start).count();
        if (opt.seconds > 0 && elapsed >= opt.seconds) {
            break;
        }

        if (now - last_tick >= tick_period) {
            // Тик «прошивки»: RC -> control -> mixer -> моторы -> физика.
            loop.step(rc, std::chrono::duration<double>(now - last_tick).count());
            last_tick = now;
        }

        mavlink_message_t msg;

        if (now - last_heartbeat >= std::chrono::seconds(1)) {
            last_heartbeat = now;
            mavlink_msg_heartbeat_pack(opt.sysid, MAV_COMP_ID_AUTOPILOT1, &msg,
                                       MAV_TYPE_AIRSHIP, MAV_AUTOPILOT_INVALID,
                                       0, 0, MAV_STATE_STANDBY);
            send_msg(msg);
        }

        if (now - last_position >= std::chrono::milliseconds(100)) {
            last_position = now;
            const auto &s = physics.state();
            // TODO(этап 1): из ядра прошивки (estimator), конвертация в NED.
            mavlink_msg_local_position_ned_pack(
                opt.sysid, MAV_COMP_ID_AUTOPILOT1, &msg, 0,
                static_cast<float>(s.x_m), static_cast<float>(s.y_m),
                static_cast<float>(-s.z_m),  // TODO: оси зала -> NED
                static_cast<float>(s.vx_mps), static_cast<float>(s.vy_mps),
                static_cast<float>(-s.vz_mps));
            send_msg(msg);
        }

        if (now - last_status >= std::chrono::seconds(1)) {
            last_status = now;
            const auto &s = loop.state();
            std::printf("t=%5.1fs  pos=(%+.2f, %+.2f, %+.2f) m  yaw=%+.2f rad  "
                        "armed=%s  thr=(%u %u %u %u)\n",
                        elapsed, s.x_m, s.y_m, s.z_m, s.yaw_rad,
                        loop.armed() ? "yes" : "no",
                        loop.throttle(0), loop.throttle(1),
                        loop.throttle(2), loop.throttle(3));
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    ::close(sock);
    std::printf("blimp_sim: done\n");
    return 0;
}
