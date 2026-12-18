// Хост-тесты mavlink::Link: команды (MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN ->
// события reboot/DFU + COMMAND_ACK), диагностика (STATUSTEXT) и флаги
// ошибок в SYS_STATUS (sensors_present/enabled/health).

#include "test_framework.hpp"

#include "blimp_config.h"
#include "core/mavlink/link.hpp"

#include <blimp/mavlink.h>

#include <cstring>
#include <vector>

namespace {

using blimp::mavlink::Event;
using blimp::mavlink::Link;
using blimp::mavlink::Telemetry;

// Кадр -> байты.
std::vector<uint8_t> to_bytes(const mavlink_message_t &msg)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);
    return std::vector<uint8_t>(buf, buf + n);
}

// COMMAND_LONG от GCS (SysID 255).
std::vector<uint8_t> command_long_frame(uint8_t target_sys, uint16_t command, float param1)
{
    mavlink_command_long_t c = {};
    c.target_system = target_sys;
    c.target_component = 0;
    c.command = command;
    c.confirmation = 0;
    c.param1 = param1;

    mavlink_message_t msg;
    mavlink_msg_command_long_encode(255, MAV_COMP_ID_MISSIONPLANNER, &msg, &c);
    return to_bytes(msg);
}

// Парсинг готовых байт.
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

TEST(reboot_command_to_bootloader)
{
    Link link;
    const auto frame = command_long_frame(BLIMP_SYSID,
                                          MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 3.0f);
    const Event ev = link.parse(frame.data(), frame.size());
    CHECK(blimp::mavlink::has(ev, Event::RebootBootloader));
    CHECK(!blimp::mavlink::has(ev, Event::Reboot));
}

TEST(reboot_command_plain)
{
    Link link;
    const auto frame =
        command_long_frame(BLIMP_SYSID, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1.0f);
    const Event ev = link.parse(frame.data(), frame.size());
    CHECK(blimp::mavlink::has(ev, Event::Reboot));
    CHECK(!blimp::mavlink::has(ev, Event::RebootBootloader));
}

TEST(reboot_command_shutdown_denied)
{
    Link link;
    const auto frame =
        command_long_frame(BLIMP_SYSID, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 2.0f);
    const Event ev = link.parse(frame.data(), frame.size());
    CHECK(ev == Event::None);

    // COMMAND_ACK с DENIED уходит первым «должным» сообщением.
    uint8_t buf[blimp::mavlink::kMaxFrameLen];
    Telemetry tlm;
    const size_t n = link.encode_due(1000, tlm, buf, sizeof(buf));
    CHECK(n > 0);
    mavlink_message_t msg;
    CHECK(parse_frame(buf, n, msg));
    CHECK(msg.msgid == MAVLINK_MSG_ID_COMMAND_ACK);
    mavlink_command_ack_t ack = {};
    mavlink_msg_command_ack_decode(&msg, &ack);
    CHECK(ack.command == MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN);
    CHECK(ack.result == MAV_RESULT_DENIED);
}

TEST(reboot_command_wrong_target_ignored)
{
    Link link;
    const auto frame =
        command_long_frame(BLIMP_SYSID + 1, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 3.0f);
    const Event ev = link.parse(frame.data(), frame.size());
    CHECK(ev == Event::None);

    uint8_t buf[blimp::mavlink::kMaxFrameLen];
    Telemetry tlm;
    // И ACK не ставится: первым уйдёт HEARTBEAT.
    const size_t n = link.encode_due(1000, tlm, buf, sizeof(buf));
    CHECK(n > 0);
    mavlink_message_t msg;
    CHECK(parse_frame(buf, n, msg));
    CHECK(msg.msgid == MAVLINK_MSG_ID_HEARTBEAT);
}

TEST(command_ack_accepted_priority)
{
    Link link;
    const auto frame = command_long_frame(BLIMP_SYSID,
                                          MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 3.0f);
    link.parse(frame.data(), frame.size());

    // ACK — раньше периодики (HEARTBEAT «должен» сразу).
    uint8_t buf[blimp::mavlink::kMaxFrameLen];
    Telemetry tlm;
    const size_t n = link.encode_due(1000, tlm, buf, sizeof(buf));
    CHECK(n > 0);
    mavlink_message_t msg;
    CHECK(parse_frame(buf, n, msg));
    CHECK(msg.msgid == MAVLINK_MSG_ID_COMMAND_ACK);
    mavlink_command_ack_t ack = {};
    mavlink_msg_command_ack_decode(&msg, &ack);
    CHECK(ack.command == MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN);
    CHECK(ack.result == MAV_RESULT_ACCEPTED);

    // Следующий — периодика (HEARTBEAT).
    const size_t n2 = link.encode_due(1000, tlm, buf, sizeof(buf));
    CHECK(n2 > 0);
    CHECK(parse_frame(buf, n2, msg));
    CHECK(msg.msgid == MAVLINK_MSG_ID_HEARTBEAT);
}

TEST(unknown_command_ack_unsupported)
{
    Link link;
    const auto frame = command_long_frame(BLIMP_SYSID, MAV_CMD_REQUEST_MESSAGE, 0.0f);
    const Event ev = link.parse(frame.data(), frame.size());
    CHECK(ev == Event::None);

    uint8_t buf[blimp::mavlink::kMaxFrameLen];
    Telemetry tlm;
    const size_t n = link.encode_due(1000, tlm, buf, sizeof(buf));
    CHECK(n > 0);
    mavlink_message_t msg;
    CHECK(parse_frame(buf, n, msg));
    CHECK(msg.msgid == MAVLINK_MSG_ID_COMMAND_ACK);
    mavlink_command_ack_t ack = {};
    mavlink_msg_command_ack_decode(&msg, &ack);
    CHECK(ack.command == MAV_CMD_REQUEST_MESSAGE);
    CHECK(ack.result == MAV_RESULT_UNSUPPORTED);
}

TEST(reboot_command_fragmented_stream)
{
    // Кадр, порванный на куски по 3 байта (поток UART рвётся между вызовами).
    Link link;
    const auto frame = command_long_frame(BLIMP_SYSID,
                                          MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 3.0f);
    Event ev = Event::None;
    for (size_t i = 0; i < frame.size(); i += 3) {
        const size_t n = (frame.size() - i < 3) ? frame.size() - i : 3;
        ev |= link.parse(&frame[i], n);
    }
    CHECK(blimp::mavlink::has(ev, Event::RebootBootloader));
}

TEST(statustext_diagnostics)
{
    Link link;
    link.log_status(MAV_SEVERITY_ERROR, "radio uart: FAIL");

    uint8_t buf[blimp::mavlink::kMaxFrameLen];
    Telemetry tlm;
    const size_t n = link.encode_due(1000, tlm, buf, sizeof(buf));
    CHECK(n > 0);
    mavlink_message_t msg;
    CHECK(parse_frame(buf, n, msg));
    CHECK(msg.msgid == MAVLINK_MSG_ID_STATUSTEXT);
    mavlink_statustext_t st = {};
    mavlink_msg_statustext_decode(&msg, &st);
    CHECK(st.severity == MAV_SEVERITY_ERROR);
    CHECK(std::strcmp(st.text, "radio uart: FAIL") == 0);

    // После выдачи — очередь пуста, уходит периодика.
    const size_t n2 = link.encode_due(1000, tlm, buf, sizeof(buf));
    CHECK(n2 > 0);
    CHECK(parse_frame(buf, n2, msg));
    CHECK(msg.msgid == MAVLINK_MSG_ID_HEARTBEAT);
}

TEST(statustext_queue_overflow_keeps_oldest)
{
    Link link;
    for (int i = 0; i < 6; ++i) {
        const char text[2] = {static_cast<char>('0' + i), '\0'};
        link.log_status(MAV_SEVERITY_WARNING, text);
    }
    uint8_t buf[blimp::mavlink::kMaxFrameLen];
    Telemetry tlm;
    for (int i = 0; i < 4; ++i) {
        const size_t n = link.encode_due(1000, tlm, buf, sizeof(buf));
        CHECK(n > 0);
        mavlink_message_t msg;
        CHECK(parse_frame(buf, n, msg));
        CHECK(msg.msgid == MAVLINK_MSG_ID_STATUSTEXT);
        mavlink_statustext_t st = {};
        mavlink_msg_statustext_decode(&msg, &st);
        CHECK(st.text[0] == static_cast<char>('0' + i));
    }
    // Переполнение: 5-е и 6-е сообщения отброшены.
    const size_t n = link.encode_due(1000, tlm, buf, sizeof(buf));
    CHECK(n > 0);
    mavlink_message_t msg;
    CHECK(parse_frame(buf, n, msg));
    CHECK(msg.msgid == MAVLINK_MSG_ID_HEARTBEAT);
}

TEST(sys_status_sensor_health_flags)
{
    Link link;
    Telemetry tlm;
    tlm.sensors_present = MAV_SYS_STATUS_SENSOR_RC_RECEIVER |
                          MAV_SYS_STATUS_SENSOR_VISION_POSITION;
    tlm.sensors_enabled = tlm.sensors_present;
    tlm.sensors_health = MAV_SYS_STATUS_SENSOR_VISION_POSITION;  // RC потерян

    uint8_t buf[blimp::mavlink::kMaxFrameLen];
    // Очередь периодики: HEARTBEAT, затем SYS_STATUS.
    bool got = false;
    for (int i = 0; i < 8 && !got; ++i) {
        const size_t n = link.encode_due(1000, tlm, buf, sizeof(buf));
        CHECK(n > 0);
        mavlink_message_t msg;
        CHECK(parse_frame(buf, n, msg));
        if (msg.msgid == MAVLINK_MSG_ID_SYS_STATUS) {
            mavlink_sys_status_t s = {};
            mavlink_msg_sys_status_decode(&msg, &s);
            CHECK(s.onboard_control_sensors_present ==
                  (MAV_SYS_STATUS_SENSOR_RC_RECEIVER | MAV_SYS_STATUS_SENSOR_VISION_POSITION));
            CHECK(s.onboard_control_sensors_enabled ==
                  (MAV_SYS_STATUS_SENSOR_RC_RECEIVER | MAV_SYS_STATUS_SENSOR_VISION_POSITION));
            CHECK(s.onboard_control_sensors_health == MAV_SYS_STATUS_SENSOR_VISION_POSITION);
            got = true;
        }
    }
    CHECK(got);
}

int main()
{
    return testfw::run_all();
}
