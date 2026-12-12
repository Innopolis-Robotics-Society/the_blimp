// Хост-тесты mavlink::Link: разбор входящего потока (RC_CHANNELS_OVERRIDE ->
// каналы, RADIO_STATUS -> link) и кодирование исходящей телеметрии
// (parse-back через тот же стек).

#include "test_framework.hpp"

#include "blimp_config.h"
#include "core/mavlink/link.hpp"

#include <blimp/mavlink.h>

#include <cstring>
#include <vector>

namespace {

using blimp::mavlink::Event;
using blimp::mavlink::Link;
using blimp::mavlink::RadioStatus;
using blimp::mavlink::Telemetry;

// Кадр -> байты.
std::vector<uint8_t> to_bytes(const mavlink_message_t &msg)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);
    return std::vector<uint8_t>(buf, buf + n);
}

// RC_CHANNELS_OVERRIDE от «приёмника» (SysID 255 = GCS/радио).
std::vector<uint8_t> rc_override_frame(uint8_t target_sys, const uint16_t raw[16])
{
    mavlink_rc_channels_override_t o = {};
    o.target_system = target_sys;
    o.target_component = 0;
    o.chan1_raw = raw[0];
    o.chan2_raw = raw[1];
    o.chan3_raw = raw[2];
    o.chan4_raw = raw[3];
    o.chan5_raw = raw[4];
    o.chan6_raw = raw[5];
    o.chan7_raw = raw[6];
    o.chan8_raw = raw[7];
    o.chan9_raw = raw[8];
    o.chan10_raw = raw[9];
    o.chan11_raw = raw[10];
    o.chan12_raw = raw[11];
    o.chan13_raw = raw[12];
    o.chan14_raw = raw[13];
    o.chan15_raw = raw[14];
    o.chan16_raw = raw[15];

    mavlink_message_t msg;
    mavlink_msg_rc_channels_override_encode(255, MAV_COMP_ID_TELEMETRY_RADIO, &msg, &o);
    return to_bytes(msg);
}

std::vector<uint8_t> radio_status_frame(uint8_t txbuf)
{
    mavlink_radio_status_t r = {};
    r.rxerrors = 5;
    r.fixed = 2;
    r.rssi = 120;
    r.remrssi = 100;
    r.txbuf = txbuf;
    r.noise = 30;
    r.remnoise = 25;

    mavlink_message_t msg;
    mavlink_msg_radio_status_encode(255, MAV_COMP_ID_TELEMETRY_RADIO, &msg, &r);
    return to_bytes(msg);
}

// Парсинг готовых байт (как в test_mavlink_dialect).
bool parse_frame(const uint8_t *buf, size_t len, mavlink_message_t &out)
{
    mavlink_status_t status = {};
    bool got = false;
    for (size_t i = 0; i < len; ++i) {
        if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &out, &status)) {
            got = true;
        }
    }
    return got;
}

// Образец телеметрии с ненулевыми полями.
Telemetry sample_telemetry()
{
    Telemetry t;
    t.uptime_s = 42;
    t.armed = true;
    t.battery_mv = 7450;
    t.time_boot_ms = 1234;
    t.position_m[0] = 1.5f;
    t.position_m[1] = -2.25f;
    t.position_m[2] = 0.75f;
    t.velocity_mps[0] = 0.1f;
    t.velocity_mps[1] = 0.2f;
    t.velocity_mps[2] = -0.3f;
    t.time_us = 1234567ULL;
    t.uwb_m[0] = 4.5f;
    t.uwb_m[1] = 5.5f;
    t.uwb_m[2] = -1.25f;
    t.uwb_age_ms = 120;
    t.uwb_quality = 88;
    t.uwb_valid = true;
    t.attitude_rad[0] = 0.125f;
    t.attitude_rad[1] = -0.5f;
    t.attitude_rad[2] = 2.75f;
    t.attitude_rate_rps[0] = 0.01f;
    t.attitude_rate_rps[1] = -0.02f;
    t.attitude_rate_rps[2] = 0.03f;
    for (size_t i = 0; i < 16; ++i) {
        t.rc_us[i] = static_cast<uint16_t>(1000 + 10 * i);
    }
    return t;
}

// Прогоняет рейт-планировщик: [t0, t1) с шагом 1 мс, собирает кадры.
struct Captured {
    std::vector<uint32_t> t_ms;
    std::vector<mavlink_message_t> msg;
};

Captured capture(Link &link, const Telemetry &t, uint32_t t0, uint32_t t1)
{
    Captured c;
    for (uint32_t now = t0; now < t1; ++now) {
        uint8_t buf[blimp::mavlink::kMaxFrameLen];
        const size_t n = link.encode_due(now, t, buf, sizeof(buf));
        if (n > 0) {
            mavlink_message_t msg = {};
            CHECK(parse_frame(buf, n, msg));
            c.t_ms.push_back(now);
            c.msg.push_back(msg);
        }
    }
    return c;
}

// Время и индекс первого кадра msgid (или {0, size()} — не найден).
bool first_of(const Captured &c, uint32_t msgid, size_t *idx)
{
    for (size_t i = 0; i < c.msg.size(); ++i) {
        if (c.msg[i].msgid == msgid) {
            *idx = i;
            return true;
        }
    }
    return false;
}

}  // namespace

TEST(rc_override_decodes_to_channels)
{
    Link link;
    const uint16_t raw[16] = {1500, 1750, 988, 2012, 1200, 1300, 1400, 1600,
                              1700, 1900, 1100, 1250, 1350, 1450, 1550, 1650};
    const auto frame = rc_override_frame(BLIMP_SYSID, raw);

    const Event ev = link.parse(frame.data(), frame.size());
    CHECK(has(ev, Event::RcChannels));
    CHECK(!has(ev, Event::RadioStatus));

    for (size_t i = 0; i < 16; ++i) {
        CHECK(link.rc().us[i] == raw[i]);
        CHECK_NEAR(link.rc().norm[i], (static_cast<float>(raw[i]) - 1500.0f) / 512.0f, 1e-6);
    }
    CHECK_NEAR(link.rc().norm[3], 1.0f, 1e-6);   // 2012 -> +1
    CHECK_NEAR(link.rc().norm[2], -1.0f, 1e-6);  // 988 -> -1
}

TEST(rc_override_ignored_values_keep_previous)
{
    Link link;
    uint16_t raw[16];
    for (size_t i = 0; i < 16; ++i) {
        raw[i] = 1200;
    }
    const auto first = rc_override_frame(BLIMP_SYSID, raw);
    link.parse(first.data(), first.size());

    // 65535 (ignore), 0 (release), 65534 (release ch9-18) — держим прежнее;
    // значение выше шкалы — ограничивается максимумом.
    raw[0] = 65535;
    raw[1] = 0;
    raw[2] = 65534;
    raw[3] = 2500;
    const auto frame = rc_override_frame(BLIMP_SYSID, raw);
    const Event ev = link.parse(frame.data(), frame.size());

    CHECK(has(ev, Event::RcChannels));
    CHECK(link.rc().us[0] == 1200);
    CHECK(link.rc().us[1] == 1200);
    CHECK(link.rc().us[2] == 1200);
    CHECK(link.rc().us[3] == blimp::rc::kRcUsMax);
    CHECK_NEAR(link.rc().norm[3], 1.0f, 1e-6);
    CHECK(link.rc().us[4] == 1200);
}

TEST(rc_override_wrong_target_ignored)
{
    Link link;
    uint16_t raw[16];
    for (size_t i = 0; i < 16; ++i) {
        raw[i] = 1800;
    }
    const auto wrong = rc_override_frame(2, raw);  // чужой SysID
    const Event ev = link.parse(wrong.data(), wrong.size());
    CHECK(ev == Event::None);
    CHECK(link.rc().us[0] == 1500);  // нейтральные значения по умолчанию

    // Target SysID = 0 (broadcast) — принимаем.
    const auto broadcast = rc_override_frame(0, raw);
    CHECK(has(link.parse(broadcast.data(), broadcast.size()), Event::RcChannels));
    CHECK(link.rc().us[0] == 1800);
}

TEST(rc_override_survives_fragmented_stream)
{
    Link link;
    uint16_t raw[16];
    for (size_t i = 0; i < 16; ++i) {
        raw[i] = 1600;
    }
    const auto frame = rc_override_frame(BLIMP_SYSID, raw);

    // Кадр порван между двумя вызовами parse() + мусор впереди.
    const size_t half = frame.size() / 2;
    CHECK(link.parse(frame.data(), half) == Event::None);
    CHECK(link.parse(frame.data() + half, frame.size() - half) == Event::RcChannels);
    CHECK(link.rc().us[0] == 1600);
}

TEST(interleaved_sources_do_not_corrupt_frames)
{
    Link link;
    const Telemetry t = sample_telemetry();
    // Кадр COMMAND_LONG, разорванный пополам, а между кусками — байты
    // ДРУГОГО источника (как мусор радиопотока внутри USB-фрагментов).
    mavlink_message_t msg = {};
    mavlink_msg_command_long_pack(255, 1, &msg, 1, 1,
                                  MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
                                  0, 3.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    uint8_t frame[64] = {};
    const size_t n = mavlink_msg_to_send_buffer(frame, &msg);
    CHECK(n > 0);
    const size_t half = n / 2;
    const uint8_t radio_noise[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x11};
    CHECK(link.parse(radio_noise, sizeof(radio_noise), Link::Source::Radio) == Event::None);
    CHECK(link.parse(frame, half, Link::Source::Usb) == Event::None);
    CHECK(link.parse(radio_noise, sizeof(radio_noise), Link::Source::Radio) == Event::None);
    const Event ev = link.parse(frame + half, n - half, Link::Source::Usb);
    CHECK(has(ev, Event::RebootBootloader));
    (void)t;
}

TEST(net_source_has_own_parser)
{
    // Фикс MAJOR-2 (Source::Net, rx_[3]): net-поток (blimpnet-мост) и USB
    // не должны рвать кадры друг друга. Полкадра с одного источника, между
    // кусками — мусор ДРУГОГО (и наоборот): кадры собираются, состояние
    // парсеров независимо. Регрессия enum/массива будет поймана здесь.
    Link link;
    uint16_t raw[16];
    for (size_t i = 0; i < 16; ++i) {
        raw[i] = 1700;
    }
    const auto net_frame = rc_override_frame(BLIMP_SYSID, raw);
    const size_t half = net_frame.size() / 2;
    const uint8_t other_noise[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x11};
    CHECK(link.parse(net_frame.data(), half, Link::Source::Net) == Event::None);
    CHECK(link.parse(other_noise, sizeof(other_noise), Link::Source::Usb) ==
          Event::None);
    CHECK(link.parse(net_frame.data() + half, net_frame.size() - half,
                     Link::Source::Net) == Event::RcChannels);
    CHECK(link.rc().us[0] == 1700);
    // И наоборот: полкадра с Usb, мусор с Net.
    for (size_t i = 0; i < 16; ++i) {
        raw[i] = 1300;
    }
    const auto usb_frame = rc_override_frame(BLIMP_SYSID, raw);
    const size_t half2 = usb_frame.size() / 2;
    CHECK(link.parse(usb_frame.data(), half2, Link::Source::Usb) == Event::None);
    CHECK(link.parse(other_noise, sizeof(other_noise), Link::Source::Net) ==
          Event::None);
    CHECK(link.parse(usb_frame.data() + half2, usb_frame.size() - half2,
                     Link::Source::Usb) == Event::RcChannels);
    CHECK(link.rc().us[0] == 1300);
}

TEST(radio_status_updates_link)
{
    Link link;
    const auto frame = radio_status_frame(77);

    const Event ev = link.parse(frame.data(), frame.size());
    CHECK(has(ev, Event::RadioStatus));
    CHECK(!has(ev, Event::RcChannels));

    const RadioStatus &radio = link.radio();
    CHECK(radio.valid);
    CHECK(radio.txbuf == 77);
    CHECK(radio.rssi == 120);
    CHECK(radio.remrssi == 100);
    CHECK(radio.noise == 30);
    CHECK(radio.remnoise == 25);
    CHECK(radio.rxerrors == 5);
    CHECK(radio.fixed == 2);
}

TEST(telemetry_encode_parse_back)
{
    Link link;
    const Telemetry t = sample_telemetry();
    const Captured c = capture(link, t, 0, 2000);
    CHECK(c.msg.size() >= 4);

    // Приоритет планировщика: HEARTBEAT -> SYS_STATUS -> LOCAL_POSITION_NED
    // -> BLIMP_UWB_STATUS.
    CHECK(c.msg[0].msgid == MAVLINK_MSG_ID_HEARTBEAT);
    CHECK(c.msg[1].msgid == MAVLINK_MSG_ID_SYS_STATUS);
    CHECK(c.msg[2].msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED);
    CHECK(c.msg[3].msgid == MAVLINK_MSG_ID_BLIMP_UWB_STATUS);

    // HEARTBEAT.
    size_t idx = 0;
    CHECK(first_of(c, MAVLINK_MSG_ID_HEARTBEAT, &idx));
    CHECK(c.msg[idx].sysid == BLIMP_SYSID);
    CHECK(c.msg[idx].compid == MAV_COMP_ID_AUTOPILOT1);
    mavlink_heartbeat_t hb = {};
    mavlink_msg_heartbeat_decode(&c.msg[idx], &hb);
    CHECK(hb.type == MAV_TYPE_AIRSHIP);
    CHECK(hb.autopilot == MAV_AUTOPILOT_GENERIC);
    CHECK((hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0);
    CHECK(hb.custom_mode == 0);

    // SYS_STATUS.
    CHECK(first_of(c, MAVLINK_MSG_ID_SYS_STATUS, &idx));
    mavlink_sys_status_t sys = {};
    mavlink_msg_sys_status_decode(&c.msg[idx], &sys);
    CHECK(sys.voltage_battery == 7450);

    // LOCAL_POSITION_NED.
    CHECK(first_of(c, MAVLINK_MSG_ID_LOCAL_POSITION_NED, &idx));
    mavlink_local_position_ned_t pos = {};
    mavlink_msg_local_position_ned_decode(&c.msg[idx], &pos);
    CHECK(pos.time_boot_ms == 1234);
    CHECK_NEAR(pos.x, 1.5f, 1e-6);
    CHECK_NEAR(pos.y, -2.25f, 1e-6);
    CHECK_NEAR(pos.z, 0.75f, 1e-6);
    CHECK_NEAR(pos.vx, 0.1f, 1e-6);
    CHECK_NEAR(pos.vy, 0.2f, 1e-6);
    CHECK_NEAR(pos.vz, -0.3f, 1e-6);

    // BLIMP_UWB_STATUS (диалект).
    CHECK(first_of(c, MAVLINK_MSG_ID_BLIMP_UWB_STATUS, &idx));
    mavlink_blimp_uwb_status_t uwb = {};
    mavlink_msg_blimp_uwb_status_decode(&c.msg[idx], &uwb);
    CHECK(uwb.time_usec == 1234567ULL);
    CHECK_NEAR(uwb.x_m, 4.5f, 1e-6);
    CHECK_NEAR(uwb.y_m, 5.5f, 1e-6);
    CHECK_NEAR(uwb.z_m, -1.25f, 1e-6);
    CHECK(uwb.age_ms == 120);
    CHECK(uwb.quality == 88);
    CHECK(uwb.valid == 1);

    // ATTITUDE.
    CHECK(first_of(c, MAVLINK_MSG_ID_ATTITUDE, &idx));
    mavlink_attitude_t att = {};
    mavlink_msg_attitude_decode(&c.msg[idx], &att);
    CHECK(att.time_boot_ms == 1234);
    CHECK_NEAR(att.roll, 0.125f, 1e-6);
    CHECK_NEAR(att.pitch, -0.5f, 1e-6);
    CHECK_NEAR(att.yaw, 2.75f, 1e-6);
    CHECK_NEAR(att.rollspeed, 0.01f, 1e-6);
    CHECK_NEAR(att.pitchspeed, -0.02f, 1e-6);
    CHECK_NEAR(att.yawspeed, 0.03f, 1e-6);

    // RC_CHANNELS (эхо ручек, «стик-эхо»).
    CHECK(first_of(c, MAVLINK_MSG_ID_RC_CHANNELS, &idx));
    mavlink_rc_channels_t rc = {};
    mavlink_msg_rc_channels_decode(&c.msg[idx], &rc);
    CHECK(rc.chancount == 16);
    CHECK(rc.chan1_raw == 1000);
    CHECK(rc.chan2_raw == 1010);
    CHECK(rc.chan16_raw == 1150);
}

TEST(telemetry_rate_scheduler_paces_messages)
{
    Link link;
    const Telemetry t = sample_telemetry();
    const Captured c = capture(link, t, 0, 2000);

    const uint32_t periods[] = {BLIMP_HEARTBEAT_PERIOD_MS, BLIMP_SYS_STATUS_PERIOD_MS,
                                BLIMP_LOCAL_POSITION_PERIOD_MS, BLIMP_UWB_STATUS_PERIOD_MS,
                                BLIMP_ATTITUDE_PERIOD_MS, BLIMP_RC_CHANNELS_PERIOD_MS};
    const uint32_t msgids[] = {MAVLINK_MSG_ID_HEARTBEAT, MAVLINK_MSG_ID_SYS_STATUS,
                               MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                               MAVLINK_MSG_ID_BLIMP_UWB_STATUS, MAVLINK_MSG_ID_ATTITUDE,
                               MAVLINK_MSG_ID_RC_CHANNELS};

    for (size_t k = 0; k < 6; ++k) {
        size_t count = 0;
        uint32_t last = 0;
        bool first = true;
        for (size_t i = 0; i < c.msg.size(); ++i) {
            if (c.msg[i].msgid != msgids[k]) {
                continue;
            }
            ++count;
            if (!first) {
                const uint32_t delta = c.t_ms[i] - last;
                CHECK(delta >= periods[k]);          // не чаще периода
                CHECK(delta <= periods[k] + 4);      // арбитраж — до 4 тиков
            }
            last = c.t_ms[i];
            first = false;
        }
        CHECK(count >= 2000 / periods[k] - 1);
        CHECK(count <= 2000 / periods[k] + 1);
    }
}

TEST(flow_control_gates_radio_write_only)
{
    // Телеметрия кодируется ВСЕГДА; flow control прикрывает ТОЛЬКО запись в
    // радио (раньше пауза радио морозила всю телеметрию — USB молчал).
    Link link;
    const Telemetry t = sample_telemetry();
    uint8_t buf[blimp::mavlink::kMaxFrameLen];
    CHECK(link.radio_tx_allowed());  // статуса радио нет — пишем

    // Мало места в TX-буфере приёмника — радио нельзя...
    const auto low = radio_status_frame(30);
    CHECK(has(link.parse(low.data(), low.size()), Event::RadioStatus));
    CHECK(!link.radio_tx_allowed());
    // ...но encode_due продолжает отдавать кадры (USB не голодает).
    CHECK(link.encode_due(0, t, buf, sizeof(buf)) > 0);
    CHECK(link.encode_due(1000, t, buf, sizeof(buf)) > 0);

    // Буфер приёмника освободился — радио снова можно.
    const auto high = radio_status_frame(80);
    link.parse(high.data(), high.size());
    CHECK(link.radio_tx_allowed());
}

TEST(flow_control_never_blocks_encoding)
{
    // Даже при пустом буфере радио кадр кодируется (USB не голодает) —
    // гейтится только запись в радио (см. radio_tx_allowed).
    Link link;
    const Telemetry t = sample_telemetry();
    uint8_t buf[blimp::mavlink::kMaxFrameLen];

    const auto low = radio_status_frame(40);
    link.parse(low.data(), low.size());
    CHECK(!link.radio_tx_allowed());
    CHECK(link.encode_due(0, t, buf, sizeof(buf)) > 0);
}

TEST(encode_respects_buffer_size)
{
    Link link;
    const Telemetry t = sample_telemetry();
    uint8_t small[blimp::mavlink::kMaxFrameLen];

    CHECK(link.encode_due(0, t, small, 4) == 0);  // буфер мал — не теряем слот
    CHECK(link.encode_due(0, t, small, sizeof(small)) > 0);  // сообщение «должно»
}

int main()
{
    return testfw::run_all();
}
