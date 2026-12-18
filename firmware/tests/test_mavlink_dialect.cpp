#include "test_framework.hpp"

#include <blimp/mavlink.h>

#include <cstring>

namespace {

// Golden-вектор BLIMP_UWB_STATUS: вычислен pymavlink (scripts/golden_vectors.py),
// значения полей должны совпадать с VECTOR_UWB_STATUS в этом файле.
// Регрессия: если наши байты разойдутся с pymavlink/QGC — тест упадёт.
const uint8_t kGoldenUwbStatus[] = {
    0xfd, 0x18, 0x00, 0x00, 0x07, 0x01, 0xc5, 0xb0, 0x36, 0x00,
    0x40, 0x42, 0x0f, 0x00, 0x00, 0x00, 0x00, 0x00,  // time_usec = 1000000
    0x00, 0x00, 0xc0, 0x3f,                          // x_m = 1.5
    0x00, 0x00, 0x10, 0xc0,                          // y_m = -2.25
    0x00, 0x00, 0x40, 0x3f,                          // z_m = 0.75
    0x78, 0x00,                                      // age_ms = 120
    0x58,                                            // quality = 88
    0x01,                                            // valid = 1
    0xff, 0x37,                                      // CRC-16
};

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

}  // namespace

TEST(encode_matches_golden_vector)
{
    mavlink_message_t msg;
    mavlink_get_channel_status(MAVLINK_COMM_0)->current_tx_seq = 7;
    mavlink_msg_blimp_uwb_status_pack(
        1, MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY, &msg,
        1000000ULL, 1.5f, -2.25f, 0.75f, 120, 88, 1);

    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);

    CHECK(n == sizeof(kGoldenUwbStatus));
    CHECK(std::memcmp(buf, kGoldenUwbStatus, sizeof(kGoldenUwbStatus)) == 0);
}

TEST(parses_golden_vector)
{
    mavlink_message_t msg;
    CHECK(parse_frame(kGoldenUwbStatus, sizeof(kGoldenUwbStatus), msg));
    CHECK(msg.msgid == MAVLINK_MSG_ID_BLIMP_UWB_STATUS);
    CHECK(msg.sysid == 1);
    CHECK(msg.compid == MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY);

    mavlink_blimp_uwb_status_t uwb;
    mavlink_msg_blimp_uwb_status_decode(&msg, &uwb);
    CHECK(uwb.time_usec == 1000000ULL);
    CHECK_NEAR(uwb.x_m, 1.5f, 1e-6);
    CHECK_NEAR(uwb.y_m, -2.25f, 1e-6);
    CHECK_NEAR(uwb.z_m, 0.75f, 1e-6);
    CHECK(uwb.age_ms == 120);
    CHECK(uwb.quality == 88);
    CHECK(uwb.valid == 1);
}

TEST(roundtrip_arbitrary_values)
{
    mavlink_message_t msg;
    mavlink_msg_blimp_uwb_status_pack(
        3, MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY, &msg,
        42ULL, -0.5f, 100.25f, 2.0f, 7, 50, 0);

    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);

    mavlink_message_t out;
    CHECK(parse_frame(buf, n, out));
    CHECK(out.sysid == 3);

    mavlink_blimp_uwb_status_t uwb;
    mavlink_msg_blimp_uwb_status_decode(&out, &uwb);
    CHECK(uwb.time_usec == 42ULL);
    CHECK_NEAR(uwb.x_m, -0.5f, 1e-6);
    CHECK_NEAR(uwb.y_m, 100.25f, 1e-6);
    CHECK_NEAR(uwb.z_m, 2.0f, 1e-6);
    CHECK(uwb.age_ms == 7);
    CHECK(uwb.quality == 50);
    CHECK(uwb.valid == 0);
}

int main()
{
    return testfw::run_all();
}
