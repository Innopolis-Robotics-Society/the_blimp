// Хост-тест «стик-эхо» (issue #7): наблюдаемость RC-канала.
// Путь: RC_CHANNELS_OVERRIDE (вход, 16 каналов) -> состояние rc() ->
// телеметрия RC_CHANNELS (эхо принятых ручек в мкс) — проверяем, что значения
// «ушли и вернулись» корректно.
// Граничные случаи: ignore/release (65535/0/65534 — держим прежнее значение),
// значения вне рабочего диапазона (ограничиваются [988..2012]), все 16 каналов.

#include "test_framework.hpp"

#include "blimp_config.h"
#include "core/mavlink/link.hpp"

#include <blimp/mavlink.h>

#include <vector>

namespace {

using blimp::mavlink::Event;
using blimp::mavlink::Link;
using blimp::mavlink::Telemetry;

// Кадр -> байты (как в test_mavlink_link).
std::vector<uint8_t> to_bytes(const mavlink_message_t &msg)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);
    return std::vector<uint8_t>(buf, buf + n);
}

// RC_CHANNELS_OVERRIDE от «приёмника» (SysID 255 = GCS/радио).
std::vector<uint8_t> rc_override_frame(const uint16_t raw[16])
{
    mavlink_rc_channels_override_t o = {};
    o.target_system = BLIMP_SYSID;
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

// Декодирует один целый кадр из буфера.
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

// Эхо-телеметрия как в main.cpp: принятые ручки -> t.rc_us.
Telemetry echo_telemetry(const Link &link)
{
    Telemetry t;
    for (size_t i = 0; i < blimp::rc::RcChannels::kCount; ++i) {
        t.rc_us[i] = link.rc().us[i];
    }
    return t;
}

// Гоняет планировщик телеметрии до первого RC_CHANNELS (эхо) и декодирует его.
// false — за окно RC_CHANNELS не пришёл (эхо потеряно).
bool echo_back(Link &link, mavlink_rc_channels_t *out)
{
    const Telemetry t = echo_telemetry(link);
    for (uint32_t now = 0; now < 2000; ++now) {
        uint8_t buf[blimp::mavlink::kMaxFrameLen];
        const size_t n = link.encode_due(now, t, buf, sizeof(buf));
        if (n == 0) {
            continue;
        }
        mavlink_message_t msg = {};
        if (!parse_frame(buf, n, msg)) {
            return false;
        }
        if (msg.msgid == MAVLINK_MSG_ID_RC_CHANNELS) {
            mavlink_msg_rc_channels_decode(&msg, out);
            return true;
        }
    }
    return false;
}

// Значения chan1_raw..chan16_raw из декодированного RC_CHANNELS.
void echo_us(const mavlink_rc_channels_t &rc, uint16_t out[16])
{
    out[0] = rc.chan1_raw;
    out[1] = rc.chan2_raw;
    out[2] = rc.chan3_raw;
    out[3] = rc.chan4_raw;
    out[4] = rc.chan5_raw;
    out[5] = rc.chan6_raw;
    out[6] = rc.chan7_raw;
    out[7] = rc.chan8_raw;
    out[8] = rc.chan9_raw;
    out[9] = rc.chan10_raw;
    out[10] = rc.chan11_raw;
    out[11] = rc.chan12_raw;
    out[12] = rc.chan13_raw;
    out[13] = rc.chan14_raw;
    out[14] = rc.chan15_raw;
    out[15] = rc.chan16_raw;
}

}  // namespace

TEST(stick_echo_round_trip_all_channels)
{
    // Все 16 каналов «уходят и возвращаются»: значения в мкс, включая края
    // рабочего диапазона 988 и 2012.
    Link link;
    const uint16_t raw[16] = {988, 1024, 1100, 1200, 1300, 1400, 1500, 1600,
                              1700, 1800, 1900, 1950, 2012, 1111, 1536, 2000};
    const auto frame = rc_override_frame(raw);

    const Event ev = link.parse(frame.data(), frame.size());
    CHECK(has(ev, Event::RcChannels));

    // Состояние rc() — принятые ручки в мкс (норма согласована с мкс).
    for (size_t i = 0; i < 16; ++i) {
        CHECK(link.rc().us[i] == raw[i]);
    }
    CHECK_NEAR(link.rc().norm[0], -1.0f, 1e-6);   // 988 -> -1
    CHECK_NEAR(link.rc().norm[12], 1.0f, 1e-6);   // 2012 -> +1

    // Телеметрия RC_CHANNELS: эхо вернулось корректно.
    mavlink_rc_channels_t echo = {};
    CHECK(echo_back(link, &echo));
    CHECK(echo.chancount == 16);
    uint16_t got[16];
    echo_us(echo, got);
    for (size_t i = 0; i < 16; ++i) {
        CHECK(got[i] == raw[i]);
    }
}

TEST(stick_echo_ignore_release_keep_previous)
{
    // 65535 (ignore), 0 (release), 65534 (release ch9-18) — в эхо уходит
    // ПРЕЖНЕЕ значение канала; остальные каналы — новые значения.
    Link link;
    uint16_t raw[16];
    for (size_t i = 0; i < 16; ++i) {
        raw[i] = static_cast<uint16_t>(1100 + 20 * i);  // 1100..1400
    }
    const auto first = rc_override_frame(raw);
    link.parse(first.data(), first.size());

    //               1      2    3      4     5      6    7      8
    //               9     10   11     12    13     14   15     16
    const uint16_t second[16] = {
        65535, 0, 65534, 1800, 65535, 0, 65534, 1900,
        65535, 0, 65534, 1750, 65535, 0, 65534, 1250,
    };
    const uint16_t expected[16] = {
        1100, 1120, 1140, 1800, 1180, 1200, 1220, 1900,
        1260, 1280, 1300, 1750, 1340, 1360, 1380, 1250,
    };
    const auto frame = rc_override_frame(second);
    const Event ev = link.parse(frame.data(), frame.size());
    CHECK(has(ev, Event::RcChannels));

    // Состояние rc() и эхо — одинаково корректны.
    mavlink_rc_channels_t echo = {};
    CHECK(echo_back(link, &echo));
    uint16_t got[16];
    echo_us(echo, got);
    for (size_t i = 0; i < 16; ++i) {
        CHECK(link.rc().us[i] == expected[i]);
        CHECK(got[i] == expected[i]);
    }
}

TEST(stick_echo_out_of_range_clamped)
{
    // Значения вне рабочего диапазона в эхо возвращаются ОГРАНИЧЕННЫМИ
    // до [988..2012] (усечение, не потеря канала).
    Link link;
    uint16_t raw[16];
    for (size_t i = 0; i < 16; ++i) {
        raw[i] = 1500;
    }
    raw[0] = 100;   // ниже минимума -> 988
    raw[1] = 3000;  // выше максимума -> 2012
    raw[2] = 987;   // на границе снизу -> 988
    raw[3] = 2013;  // на границе сверху -> 2012
    const uint16_t expected[16] = {988, 2012, 988, 2012,
                                   1500, 1500, 1500, 1500,
                                   1500, 1500, 1500, 1500,
                                   1500, 1500, 1500, 1500};

    const auto frame = rc_override_frame(raw);
    CHECK(has(link.parse(frame.data(), frame.size()), Event::RcChannels));

    // Норма согласована с усечёнными мкс.
    CHECK_NEAR(link.rc().norm[0], -1.0f, 1e-6);
    CHECK_NEAR(link.rc().norm[1], 1.0f, 1e-6);

    mavlink_rc_channels_t echo = {};
    CHECK(echo_back(link, &echo));
    uint16_t got[16];
    echo_us(echo, got);
    for (size_t i = 0; i < 16; ++i) {
        CHECK(link.rc().us[i] == expected[i]);
        CHECK(got[i] == expected[i]);
    }
}

TEST(stick_echo_follows_successive_frames)
{
    // Наблюдаемость в динамике: эхо следует за каждым новым кадром входа,
    // не «залипает» на первом значении.
    Link link;

    uint16_t raw[16];
    for (size_t i = 0; i < 16; ++i) {
        raw[i] = static_cast<uint16_t>(1000 + 10 * i);  // 1000..1150
    }
    auto frame = rc_override_frame(raw);
    CHECK(has(link.parse(frame.data(), frame.size()), Event::RcChannels));

    mavlink_rc_channels_t echo = {};
    CHECK(echo_back(link, &echo));
    uint16_t got[16];
    echo_us(echo, got);
    for (size_t i = 0; i < 16; ++i) {
        CHECK(got[i] == raw[i]);
    }

    for (size_t i = 0; i < 16; ++i) {
        raw[i] = static_cast<uint16_t>(2000 - 10 * i);  // 2000..1850
    }
    frame = rc_override_frame(raw);
    CHECK(has(link.parse(frame.data(), frame.size()), Event::RcChannels));

    CHECK(echo_back(link, &echo));
    echo_us(echo, got);
    for (size_t i = 0; i < 16; ++i) {
        CHECK(got[i] == raw[i]);
    }
}

int main()
{
    return testfw::run_all();
}
