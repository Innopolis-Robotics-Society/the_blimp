// Хост-тесты параметров FC: ParamTable (живые значения, зажим, readonly),
// bind_params (полная поверхность control::Params — ADR-0005) и протокол
// MAVLink PARAM_* в mavlink::Link (REQUEST_LIST/REQUEST_READ/SET -> PARAM_VALUE).

#include "test_framework.hpp"

#include "blimp_config.h"
#include "core/control/control.hpp"
#include "core/mavlink/link.hpp"
#include "core/mavlink/params.hpp"

#include <blimp/mavlink.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace {

using blimp::control::Params;
using blimp::mavlink::Link;
using blimp::mavlink::ParamTable;
using blimp::mavlink::Telemetry;

// Кадр -> байты.
std::vector<uint8_t> to_bytes(const mavlink_message_t &msg)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);
    return std::vector<uint8_t>(buf, buf + n);
}

std::vector<uint8_t> request_list_frame(uint8_t target_sys)
{
    mavlink_param_request_list_t r = {};
    r.target_system = target_sys;
    r.target_component = 0;
    mavlink_message_t msg;
    mavlink_msg_param_request_list_encode(255, MAV_COMP_ID_MISSIONPLANNER,
                                          &msg, &r);
    return to_bytes(msg);
}

std::vector<uint8_t> request_read_frame(uint8_t target_sys, const char *name,
                                        int16_t index = -1)
{
    mavlink_param_request_read_t r = {};
    r.target_system = target_sys;
    r.target_component = 0;
    r.param_index = index;
    for (size_t i = 0; i < 16 && name[i] != '\0'; ++i) {
        r.param_id[i] = name[i];
    }
    mavlink_message_t msg;
    mavlink_msg_param_request_read_encode(255, MAV_COMP_ID_MISSIONPLANNER,
                                          &msg, &r);
    return to_bytes(msg);
}

std::vector<uint8_t> param_set_frame(uint8_t target_sys, const char *name,
                                     float value)
{
    mavlink_param_set_t s = {};
    s.target_system = target_sys;
    s.target_component = 0;
    s.param_value = value;
    s.param_type = MAV_PARAM_TYPE_REAL32;
    for (size_t i = 0; i < 16 && name[i] != '\0'; ++i) {
        s.param_id[i] = name[i];
    }
    mavlink_message_t msg;
    mavlink_msg_param_set_encode(255, MAV_COMP_ID_MISSIONPLANNER, &msg, &s);
    return to_bytes(msg);
}

// Собрать до limit «должных» сообщений линка (одно — за вызов encode_due,
// время двигается). Возвращает число собранных.
size_t collect(Link &link, uint32_t &now_ms, std::vector<mavlink_message_t> &out,
               size_t limit)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    Telemetry t;
    while (out.size() < limit) {
        const size_t n = link.encode_due(now_ms, t, buf, sizeof buf);
        now_ms += 1;
        if (n == 0) {
            break;
        }
        mavlink_status_t status = {};
        mavlink_message_t msg = {};
        for (size_t i = 0; i < n; ++i) {
            if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
                out.push_back(msg);
            }
        }
    }
    return out.size();
}

// PARAM_VALUE из собранных сообщений (в порядке появления).
std::vector<mavlink_param_value_t> param_values(
    const std::vector<mavlink_message_t> &msgs)
{
    std::vector<mavlink_param_value_t> out;
    for (const mavlink_message_t &m : msgs) {
        if (m.msgid == MAVLINK_MSG_ID_PARAM_VALUE) {
            mavlink_param_value_t v = {};
            mavlink_msg_param_value_decode(&m, &v);
            out.push_back(v);
        }
    }
    return out;
}

}  // namespace

TEST(param_table_add_find_set)
{
    ParamTable table;
    float a = 1.0f;
    float b = 2.0f;
    CHECK(table.add("A", &a, -5.0f, 5.0f));
    CHECK(table.add("B", &b, 0.0f, 10.0f));
    CHECK(table.count() == 2);
    CHECK(table.find("A") != nullptr);
    CHECK(table.find("B") != nullptr);
    CHECK(table.find("C") == nullptr);
    CHECK(table.at(0) != nullptr && std::strcmp(table.at(0)->name, "A") == 0);
    CHECK(table.at(2) == nullptr);

    CHECK(table.set(0, 3.5f));
    CHECK_NEAR(a, 3.5f, 1e-6f);
    CHECK(table.set_by_name("B", -1.0f));  // зажим к min_v
    CHECK_NEAR(b, 0.0f, 1e-6f);
    CHECK(table.set_by_name("B", 99.0f));  // зажим к max_v
    CHECK_NEAR(b, 10.0f, 1e-6f);
    CHECK(!table.set_by_name("C", 1.0f));
    CHECK(table.index_of(table.find("B")) == 1);
}

TEST(param_table_rejects_bad_add)
{
    ParamTable table;
    float v = 0.0f;
    CHECK(!table.add("", &v, 0.0f, 1.0f));
    CHECK(!table.add(nullptr, &v, 0.0f, 1.0f));
    CHECK(!table.add("NAME", nullptr, 0.0f, 1.0f));
    CHECK(!table.add("0123456789ABCDEFG", &v, 0.0f, 1.0f));  // 17 байт
    CHECK(table.add("0123456789ABCDEF", &v, 0.0f, 1.0f));   // 16 — влезает
    CHECK(!table.add("0123456789ABCDEF", &v, 0.0f, 1.0f));  // дубликат
    CHECK(table.count() == 1);
}

TEST(param_table_readonly)
{
    ParamTable table;
    float v = 7.0f;
    CHECK(table.add("RO", &v, 0.0f, 10.0f, true));
    CHECK(!table.set(0, 1.0f));
    CHECK_NEAR(v, 7.0f, 1e-6f);
}

TEST(param_table_rejects_non_finite)
{
    // NaN/Inf проходят ЛЮБОЙ зажим (сравнения с NaN ложны) — отклоняются.
    ParamTable table;
    float v = 1.5f;
    CHECK(table.add("A", &v, 0.0f, 10.0f));
    const float nan_v = std::numeric_limits<float>::quiet_NaN();
    const float inf_v = std::numeric_limits<float>::infinity();
    CHECK(!table.set(0, nan_v));
    CHECK_NEAR(v, 1.5f, 1e-6f);
    CHECK(!table.set(0, -inf_v));
    CHECK_NEAR(v, 1.5f, 1e-6f);
    CHECK(!table.set(0, inf_v));
    CHECK_NEAR(v, 1.5f, 1e-6f);
    CHECK(!table.set_by_name("A", nan_v));
    CHECK_NEAR(v, 1.5f, 1e-6f);
    // Обычные значения по-прежнему пишутся.
    CHECK(table.set(0, 2.5f));
    CHECK_NEAR(v, 2.5f, 1e-6f);
}

TEST(bind_params_full_surface)
{
    Params p;
    ParamTable table;
    const size_t n = blimp::control::bind_params(table, p);
    // Полная поверхность control::Params: 8 + 3*5 = 23 поля.
    CHECK(n == 23);
    CHECK(table.count() == 23);

    // Живые указатели: запись через таблицу меняет поле и наоборот.
    CHECK(table.set_by_name("PID_ROLL_KP", 2.5f));
    CHECK_NEAR(p.roll.kp, 2.5f, 1e-6f);
    p.pitch.kd = 0.77f;
    const ParamTable::Entry *e = table.find("PID_PITCH_KD");
    CHECK(e != nullptr);
    CHECK_NEAR(*e->value, 0.77f, 1e-6f);

    // Имена уникальны и все поля представлены (каждое поле находим).
    CHECK(table.find("POS_KP") != nullptr);
    CHECK(table.find("POS_DBAND_M") != nullptr);
    CHECK(table.find("VEL_LIM_XY_MPS") != nullptr);
    CHECK(table.find("VEL_LIM_Z_MPS") != nullptr);
    CHECK(table.find("VEL_KP_FWD") != nullptr);
    CHECK(table.find("VEL_KP_LAT") != nullptr);
    CHECK(table.find("VEL_KP_VERT") != nullptr);
    CHECK(table.find("TILT_MAX_RAD") != nullptr);
    for (const char *axis : {"ROLL", "PITCH", "YAW"}) {
        char name[32];
        for (const char *tail : {"KP", "KI", "KD", "ILIM", "OLIM"}) {
            std::snprintf(name, sizeof name, "PID_%s_%s", axis, tail);
            CHECK(table.find(name) != nullptr);
        }
    }
}

TEST(link_param_request_list_streams_all)
{
    Params p;
    ParamTable table;
    (void)blimp::control::bind_params(table, p);
    Link link;
    link.set_params(&table);

    const auto frame = request_list_frame(BLIMP_SYSID);
    (void)link.parse(frame.data(), frame.size());

    uint32_t now_ms = 1000;
    std::vector<mavlink_message_t> msgs;
    collect(link, now_ms, msgs, table.count() + 8);
    const auto values = param_values(msgs);
    CHECK(values.size() == table.count());
    for (size_t i = 0; i < values.size(); ++i) {
        CHECK(values[i].param_index == i);
        CHECK(values[i].param_count == table.count());
        CHECK(values[i].param_type == MAV_PARAM_TYPE_REAL32);
        const ParamTable::Entry *e = table.at(i);
        CHECK(std::strncmp(values[i].param_id, e->name, 16) == 0);
        CHECK_NEAR(values[i].param_value, *e->value, 1e-6f);
    }
}

TEST(link_param_request_read_by_name_and_index)
{
    Params p;
    ParamTable table;
    (void)blimp::control::bind_params(table, p);
    p.roll.kp = 3.25f;
    Link link;
    link.set_params(&table);
    uint32_t now_ms = 1000;

    // По имени.
    auto frame = request_read_frame(BLIMP_SYSID, "PID_ROLL_KP");
    (void)link.parse(frame.data(), frame.size());
    std::vector<mavlink_message_t> msgs;
    collect(link, now_ms, msgs, 4);
    auto values = param_values(msgs);
    CHECK(values.size() == 1);
    CHECK(std::strncmp(values[0].param_id, "PID_ROLL_KP", 16) == 0);
    CHECK_NEAR(values[0].param_value, 3.25f, 1e-6f);

    // По индексу.
    const ParamTable::Entry *e = table.find("PID_ROLL_KP");
    frame = request_read_frame(BLIMP_SYSID, "",
                               static_cast<int16_t>(table.index_of(e)));
    (void)link.parse(frame.data(), frame.size());
    msgs.clear();
    collect(link, now_ms, msgs, 4);
    values = param_values(msgs);
    CHECK(values.size() == 1);
    CHECK(std::strncmp(values[0].param_id, "PID_ROLL_KP", 16) == 0);

    // Неизвестное имя и индекс вне диапазона — молчим.
    frame = request_read_frame(BLIMP_SYSID, "NO_SUCH");
    (void)link.parse(frame.data(), frame.size());
    frame = request_read_frame(BLIMP_SYSID, "", 200);
    (void)link.parse(frame.data(), frame.size());
    msgs.clear();
    collect(link, now_ms, msgs, 8);
    CHECK(param_values(msgs).empty());
}

TEST(link_param_set_clamps_and_echoes)
{
    Params p;
    ParamTable table;
    (void)blimp::control::bind_params(table, p);
    Link link;
    link.set_params(&table);
    uint32_t now_ms = 1000;

    auto frame = param_set_frame(BLIMP_SYSID, "PID_YAW_KD", 50.0f);
    (void)link.parse(frame.data(), frame.size());
    std::vector<mavlink_message_t> msgs;
    collect(link, now_ms, msgs, 4);
    auto values = param_values(msgs);
    CHECK(values.size() == 1);
    CHECK(std::strncmp(values[0].param_id, "PID_YAW_KD", 16) == 0);
    CHECK_NEAR(values[0].param_value, 10.0f, 1e-6f);  // зажат к max_v
    CHECK_NEAR(p.yaw.kd, 10.0f, 1e-6f);

    // Отрицательный коэффициент зажимается к min_v.
    frame = param_set_frame(BLIMP_SYSID, "PID_YAW_KD", -1.0f);
    (void)link.parse(frame.data(), frame.size());
    msgs.clear();
    collect(link, now_ms, msgs, 4);
    values = param_values(msgs);
    CHECK(values.size() == 1);
    CHECK_NEAR(values[0].param_value, 0.0f, 1e-6f);
    CHECK_NEAR(p.yaw.kd, 0.0f, 1e-6f);

    // Неизвестное имя — молчим.
    frame = param_set_frame(BLIMP_SYSID, "NO_SUCH", 1.0f);
    (void)link.parse(frame.data(), frame.size());
    msgs.clear();
    collect(link, now_ms, msgs, 8);
    CHECK(param_values(msgs).empty());
}

TEST(link_param_set_rejects_nan)
{
    Params p;
    ParamTable table;
    (void)blimp::control::bind_params(table, p);
    Link link;
    link.set_params(&table);
    uint32_t now_ms = 1000;

    // NaN в PARAM_SET: значение не пишется (отравления контура нет),
    // эхо PARAM_VALUE — с ТЕКУЩИМ значением. Ассерции — через isfinite:
    // CHECK_NEAR с NaN молчит (fabs(NaN) > eps ложно) — тест был бы слеп.
    const float nan_v = std::numeric_limits<float>::quiet_NaN();
    auto frame = param_set_frame(BLIMP_SYSID, "PID_ROLL_KP", nan_v);
    (void)link.parse(frame.data(), frame.size());
    std::vector<mavlink_message_t> msgs;
    collect(link, now_ms, msgs, 4);
    auto values = param_values(msgs);
    CHECK(values.size() == 1);
    CHECK(std::isfinite(values[0].param_value));
    CHECK(values[0].param_value == 1.5f);
    CHECK(std::isfinite(p.roll.kp));
    CHECK(p.roll.kp == 1.5f);
}

TEST(link_param_empty_table_does_not_block_telemetry)
{
    ParamTable empty;
    Link link;
    link.set_params(&empty);
    uint32_t now_ms = 1000;
    auto frame = request_list_frame(BLIMP_SYSID);
    (void)link.parse(frame.data(), frame.size());
    std::vector<mavlink_message_t> msgs;
    collect(link, now_ms, msgs, 8);
    // Пустой список не должен гасить периодику навсегда.
    CHECK(!msgs.empty());
    CHECK(param_values(msgs).empty());
    bool periodic = false;
    for (const mavlink_message_t &m : msgs) {
        if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            periodic = true;
        }
    }
    CHECK(periodic);
}

TEST(link_param_ignores_foreign_target)
{
    Params p;
    ParamTable table;
    (void)blimp::control::bind_params(table, p);
    Link link;
    link.set_params(&table);
    uint32_t now_ms = 1000;

    // Чужой target_system (не BLIMP_SYSID и не broadcast 0) — игнор.
    auto frame = request_list_frame(2);
    (void)link.parse(frame.data(), frame.size());
    frame = request_read_frame(2, "PID_ROLL_KP");
    (void)link.parse(frame.data(), frame.size());
    frame = param_set_frame(2, "PID_ROLL_KP", 5.0f);
    (void)link.parse(frame.data(), frame.size());
    std::vector<mavlink_message_t> msgs;
    collect(link, now_ms, msgs, 8);
    CHECK(param_values(msgs).empty());
    CHECK_NEAR(p.roll.kp, 1.5f, 1e-6f);  // дефолт не тронут

    // Без таблицы параметров — тоже молчим.
    Link bare;
    frame = request_list_frame(BLIMP_SYSID);
    (void)bare.parse(frame.data(), frame.size());
    msgs.clear();
    collect(bare, now_ms, msgs, 8);
    CHECK(param_values(msgs).empty());
}

int main()
{
    return testfw::run_all();
}
