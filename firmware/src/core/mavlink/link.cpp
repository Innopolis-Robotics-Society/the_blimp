#include "core/mavlink/link.hpp"

#include "blimp_config.h"

namespace blimp::mavlink {
namespace {

// SysID/CompID борта в исходящей телеметрии.
constexpr uint8_t kSysId = static_cast<uint8_t>(BLIMP_SYSID);
constexpr uint8_t kCompId = MAV_COMP_ID_AUTOPILOT1;

// Периоды телеметрии, мс (blimp_config.h).
constexpr uint32_t kPeriodMs[] = {
    BLIMP_HEARTBEAT_PERIOD_MS,
    BLIMP_SYS_STATUS_PERIOD_MS,
    BLIMP_LOCAL_POSITION_PERIOD_MS,
    BLIMP_UWB_STATUS_PERIOD_MS,
    BLIMP_ATTITUDE_PERIOD_MS,
    BLIMP_RC_CHANNELS_PERIOD_MS,
    BLIMP_SERVO_OUTPUT_PERIOD_MS,
};

// Нормализация ширины импульса [-1..1] — как в crsf::decode_rc_channels.
float us_to_norm(uint16_t us)
{
    const float norm = (static_cast<float>(us) - 1500.0f) / 512.0f;
    if (norm > 1.0f) {
        return 1.0f;
    }
    if (norm < -1.0f) {
        return -1.0f;
    }
    return norm;
}

// Длина кадра в байтах по заголовку сообщения (MAVLink 2: 12 служебных + CRC).
size_t frame_len(const mavlink_message_t &msg)
{
    size_t overhead = (msg.magic == MAVLINK_STX) ? 12u : 8u;  // заголовок + CRC
    if (msg.incompat_flags & MAVLINK_IFLAG_SIGNED) {
        overhead += 13u;
    }
    return overhead + msg.len;
}

}  // namespace

Link::Link()
{
    // Нейтральные ручки до первого RC_CHANNELS_OVERRIDE.
    for (size_t i = 0; i < rc::RcChannels::kCount; ++i) {
        rc_.us[i] = 1500;
        rc_.norm[i] = 0.0f;
    }
}

/* ==================== Приём ==================== */

Event Link::parse(const uint8_t *data, size_t len, Source src)
{
    Event events = Event::None;
    if (data == nullptr) {
        return events;
    }
    ParserState &rx = rx_[static_cast<uint8_t>(src)];

    for (size_t i = 0; i < len; ++i) {
        mavlink_message_t msg = {};
        mavlink_status_t msg_status = {};
        const uint8_t framing =
            mavlink_frame_char_buffer(&rx.msg, &rx.status, data[i], &msg, &msg_status);
        if (framing != MAVLINK_FRAMING_OK) {
            continue;
        }

        if (msg.msgid == MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE) {
            mavlink_rc_channels_override_t o = {};
            mavlink_msg_rc_channels_override_decode(&msg, &o);
            // Адресация: приёмник шлёт на Target SysID (BLIMP_SYSID).
            if ((o.target_system == 0 || o.target_system == kSysId) &&
                (o.target_component == 0 || o.target_component == kCompId)) {
                apply_rc_override(o);
                events |= Event::RcChannels;
            }
        } else if (msg.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            mavlink_command_long_t c = {};
            mavlink_msg_command_long_decode(&msg, &c);
            if ((c.target_system == 0 || c.target_system == kSysId) &&
                (c.target_component == 0 || c.target_component == kCompId)) {
                events |= handle_command_long(c);
            }
        } else if (msg.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_LIST) {
            mavlink_param_request_list_t r = {};
            mavlink_msg_param_request_list_decode(&msg, &r);
            if ((r.target_system == 0 || r.target_system == kSysId) &&
                (r.target_component == 0 || r.target_component == kCompId) &&
                params_ != nullptr) {
                param_list_active_ = true;
                param_list_index_ = 0;
            }
        } else if (msg.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
            mavlink_param_request_read_t r = {};
            mavlink_msg_param_request_read_decode(&msg, &r);
            if ((r.target_system == 0 || r.target_system == kSysId) &&
                (r.target_component == 0 || r.target_component == kCompId)) {
                handle_param_request_read(r);
            }
        } else if (msg.msgid == MAVLINK_MSG_ID_PARAM_SET) {
            mavlink_param_set_t s = {};
            mavlink_msg_param_set_decode(&msg, &s);
            if ((s.target_system == 0 || s.target_system == kSysId) &&
                (s.target_component == 0 || s.target_component == kCompId)) {
                handle_param_set(s);
            }
        } else if (msg.msgid == MAVLINK_MSG_ID_RADIO_STATUS) {
            mavlink_radio_status_t r = {};
            mavlink_msg_radio_status_decode(&msg, &r);
            radio_.rssi = r.rssi;
            radio_.remrssi = r.remrssi;
            radio_.txbuf = r.txbuf;
            radio_.noise = r.noise;
            radio_.remnoise = r.remnoise;
            radio_.rxerrors = r.rxerrors;
            radio_.fixed = r.fixed;
            radio_.valid = true;
            events |= Event::RadioStatus;
        }
    }
    return events;
}

void Link::apply_rc_override(const mavlink_rc_channels_override_t &o)
{
    const uint16_t raw[rc::RcChannels::kCount] = {
        o.chan1_raw,  o.chan2_raw,  o.chan3_raw,  o.chan4_raw,
        o.chan5_raw,  o.chan6_raw,  o.chan7_raw,  o.chan8_raw,
        o.chan9_raw,  o.chan10_raw, o.chan11_raw, o.chan12_raw,
        o.chan13_raw, o.chan14_raw, o.chan15_raw, o.chan16_raw,
    };

    for (size_t i = 0; i < rc::RcChannels::kCount; ++i) {
        // 0 (release) и 65534/65535 (ignore/release по спеке MAVLink) —
        // держим прежнее значение канала.
        if (raw[i] == 0 || raw[i] >= 65534u) {
            continue;
        }
        uint16_t us = raw[i];
        if (us < rc::kRcUsMin) {
            us = rc::kRcUsMin;
        } else if (us > rc::kRcUsMax) {
            us = rc::kRcUsMax;
        }
        rc_.us[i] = us;
        rc_.norm[i] = us_to_norm(us);
    }
}

void Link::handle_param_request_read(const mavlink_param_request_read_t &r)
{
    if (params_ == nullptr) {
        return;
    }
    size_t index = 0;
    if (r.param_index >= 0) {
        if (params_->at(static_cast<size_t>(r.param_index)) == nullptr) {
            return;  // индекс вне диапазона — молчим (по спеке)
        }
        index = static_cast<size_t>(r.param_index);
    } else {
        // param_id — NUL-дополненный, до 16 байт.
        char name[ParamTable::kNameLen + 1] = {};
        for (size_t i = 0; i < ParamTable::kNameLen; ++i) {
            name[i] = r.param_id[i];
        }
        const ParamTable::Entry *e = params_->find(name);
        if (e == nullptr) {
            return;  // нет такого параметра — молчим
        }
        index = params_->index_of(e);
    }
    param_value_index_ = static_cast<uint16_t>(index);
    param_value_pending_ = true;
}

void Link::handle_param_set(const mavlink_param_set_t &s)
{
    if (params_ == nullptr) {
        return;
    }
    char name[ParamTable::kNameLen + 1] = {};
    for (size_t i = 0; i < ParamTable::kNameLen; ++i) {
        name[i] = s.param_id[i];
    }
    const ParamTable::Entry *e = params_->find(name);
    if (e == nullptr) {
        return;  // нет такого — молчим
    }
    // readonly не меняется, но PARAM_VALUE-эхо гарантируется (текущее
    // значение; не-конечное значение отклоняется ParamTable::set).
    (void)params_->set_by_name(name, s.param_value);
    param_value_index_ = static_cast<uint16_t>(params_->index_of(e));
    param_value_pending_ = true;
}

Event Link::handle_command_long(const mavlink_command_long_t &c)
{
    uint8_t result = MAV_RESULT_UNSUPPORTED;
    Event event = Event::None;

    if (c.command == MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN) {
        // param1: 0 — ничего, 1 — reboot, 2 — shutdown, 3 — reboot в bootloader
        // (остаться до обновления) — наш программный вход в USB DFU.
        if (c.param1 == 0.0f) {
            result = MAV_RESULT_ACCEPTED;
        } else if (c.param1 == 1.0f) {
            result = MAV_RESULT_ACCEPTED;
            event = Event::Reboot;
        } else if (c.param1 == 3.0f) {
            result = MAV_RESULT_ACCEPTED;
            event = Event::RebootBootloader;
        } else {
            result = MAV_RESULT_DENIED;  // shutdown и прочее не поддерживаем
        }
    }

    // Ответ — в очередь (отправляется encode_due раньше периодики).
    ack_command_ = c.command;
    ack_result_ = result;
    ack_pending_ = true;
    return event;
}

void Link::log_status(uint8_t severity, const char *text)
{
    if (text == nullptr) {
        return;
    }
    const uint8_t used = static_cast<uint8_t>(status_tail_ - status_head_);
    if (used >= kStatusQueueLen) {
        status_dropped_ = status_dropped_ + 1;
        return;
    }
    char *dst = status_text_[status_tail_ % kStatusQueueLen];
    size_t i = 0;
    for (; i + 1 < kStatusTextLen && text[i] != '\0'; ++i) {
        dst[i] = text[i];
    }
    for (; i < kStatusTextLen; ++i) {
        dst[i] = '\0';
    }
    status_severity_[status_tail_ % kStatusQueueLen] = severity;
    status_tail_ = static_cast<uint8_t>(status_tail_ + 1);
}

/* ==================== Передача ==================== */

bool Link::due(uint8_t kind, uint32_t now_ms) const
{
    return !sent_[kind] || (now_ms - last_ms_[kind]) >= kPeriodMs[kind];
}

size_t Link::encode_due(uint32_t now_ms, const Telemetry &t, uint8_t *out, size_t cap)
{
    // Приоритет: ответ на команду -> диагностика -> периодика.
    // (Flow control — НЕ здесь: см. radio_tx_allowed — он прикрывает только
    // запись в радио, чтобы не морозить телеметрию для USB.)
    if (ack_pending_) {
        const size_t n = encode_command_ack(out, cap);
        if (n > 0) {
            ack_pending_ = false;
        }
        return n;
    }
    if (status_head_ != status_tail_) {
        const size_t n = encode_statustext(out, cap);
        if (n > 0) {
            status_head_ = static_cast<uint8_t>(status_head_ + 1);
        }
        return n;
    }
    // PARAM_VALUE: одиночный ответ (READ/SET) имеет приоритет над потоком
    // списка; список выдаётся по одному сообщению за вызов.
    if (param_value_pending_) {
        const size_t n = encode_param_value(param_value_index_, out, cap);
        if (n > 0) {
            param_value_pending_ = false;
        }
        return n;
    }
    if (param_list_active_) {
        if (params_ == nullptr || params_->count() == 0) {
            // Пустая таблица не должна блокировать периодику навсегда.
            param_list_active_ = false;
        } else {
            const size_t n = encode_param_value(param_list_index_, out, cap);
            if (n == 0) {
                return 0;  // буфер мал — не помечаем отправленным
            }
            ++param_list_index_;
            if (param_list_index_ >= params_->count()) {
                param_list_active_ = false;
            }
            return n;
        }
    }

    for (uint8_t kind = 0; kind < kMsgKinds; ++kind) {
        if (!due(kind, now_ms)) {
            continue;
        }
        size_t n = 0;
        switch (kind) {
        case kHeartbeat:
            n = encode_heartbeat(t, out, cap);
            break;
        case kSysStatus:
            n = encode_sys_status(t, out, cap);
            break;
        case kLocalPosition:
            n = encode_local_position(t, out, cap);
            break;
        case kAttitude:
            n = encode_attitude(t, out, cap);
            break;
        case kRcChannels:
            n = encode_rc_channels(t, out, cap);
            break;
        case kServoOutput:
            n = encode_servo_output(t, out, cap);
            break;
        default:
            n = encode_uwb_status(t, out, cap);
            break;
        }
        if (n == 0) {
            return 0;  // буфер мал — не помечаем отправленным
        }
        last_ms_[kind] = now_ms;
        sent_[kind] = true;
        return n;
    }
    return 0;
}

bool Link::radio_tx_allowed() const
{
    // Пропускаем запись в радио, пока его буфер не освободится >= PAUSE%.
    // Правило без залипающегося состояния: раньше паука «залипалась» между
    // PAUSE и RESUME и телеметрия для USB молчала навсегда.
    if (!radio_.valid) {
        return true;  // статуса радио нет — не гадаем, пишем
    }
    return radio_.txbuf >= BLIMP_TXBUF_PAUSE_PCT;
}

size_t Link::encode_heartbeat(const Telemetry &t, uint8_t *out, size_t cap)
{
    uint8_t base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    if (t.armed) {
        base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
    }
    mavlink_message_t msg = {};
    mavlink_msg_heartbeat_pack(kSysId, kCompId, &msg, MAV_TYPE_AIRSHIP,
                               MAV_AUTOPILOT_GENERIC, base_mode, 0, MAV_STATE_ACTIVE);
    return to_buffer(msg, out, cap);
}

size_t Link::encode_sys_status(const Telemetry &t, uint8_t *out, size_t cap)
{
    mavlink_message_t msg = {};
    mavlink_msg_sys_status_pack(kSysId, kCompId, &msg,
                                t.sensors_present, t.sensors_enabled, t.sensors_health,
                                0,                    // load
                                t.battery_mv,         // voltage_battery, мВ
                                -1,                   // current_battery: нет данных
                                -1,                   // battery_remaining: нет данных
                                0, 0, 0, 0, 0, 0);    // счётчики ошибок связи
    return to_buffer(msg, out, cap);
}

size_t Link::encode_local_position(const Telemetry &t, uint8_t *out, size_t cap)
{
    mavlink_message_t msg = {};
    mavlink_msg_local_position_ned_pack(kSysId, kCompId, &msg, t.time_boot_ms,
                                        t.position_m[0], t.position_m[1], t.position_m[2],
                                        t.velocity_mps[0], t.velocity_mps[1], t.velocity_mps[2]);
    return to_buffer(msg, out, cap);
}

size_t Link::encode_rc_channels(const Telemetry &t, uint8_t *out, size_t cap)
{
    mavlink_message_t msg = {};
    mavlink_msg_rc_channels_pack(kSysId, kCompId, &msg, t.time_boot_ms,
                                 static_cast<uint8_t>(rc::RcChannels::kCount),
                                 t.rc_us[0], t.rc_us[1], t.rc_us[2], t.rc_us[3],
                                 t.rc_us[4], t.rc_us[5], t.rc_us[6], t.rc_us[7],
                                 t.rc_us[8], t.rc_us[9], t.rc_us[10], t.rc_us[11],
                                 t.rc_us[12], t.rc_us[13], t.rc_us[14], t.rc_us[15],
                                 0, 0,  // chan17/chan18 — не используются
                                 radio_.valid ? radio_.rssi : 0);
    return to_buffer(msg, out, cap);
}

size_t Link::encode_servo_output(const Telemetry &t, uint8_t *out, size_t cap)
{
    mavlink_message_t msg = {};
    mavlink_msg_servo_output_raw_pack(kSysId, kCompId, &msg,
                                      static_cast<uint64_t>(t.time_us), 0,
                                      t.motor_dshot[0], t.motor_dshot[1],
                                      t.motor_dshot[2], t.motor_dshot[3],
                                      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    return to_buffer(msg, out, cap);
}

size_t Link::encode_attitude(const Telemetry &t, uint8_t *out, size_t cap)
{
    mavlink_message_t msg = {};
    mavlink_msg_attitude_pack(kSysId, kCompId, &msg, t.time_boot_ms,
                              t.attitude_rad[0], t.attitude_rad[1], t.attitude_rad[2],
                              t.attitude_rate_rps[0], t.attitude_rate_rps[1],
                              t.attitude_rate_rps[2]);
    return to_buffer(msg, out, cap);
}

size_t Link::encode_uwb_status(const Telemetry &t, uint8_t *out, size_t cap)
{
    mavlink_message_t msg = {};
    mavlink_msg_blimp_uwb_status_pack(kSysId, kCompId, &msg, t.time_us,
                                      t.uwb_m[0], t.uwb_m[1], t.uwb_m[2],
                                      t.uwb_age_ms, t.uwb_quality, t.uwb_valid ? 1 : 0);
    return to_buffer(msg, out, cap);
}

size_t Link::encode_command_ack(uint8_t *out, size_t cap)
{
    mavlink_message_t msg = {};
    mavlink_msg_command_ack_pack(kSysId, kCompId, &msg, ack_command_, ack_result_,
                                 0 /*progress*/, 0 /*result_param2*/,
                                 0 /*target_system*/, 0 /*target_component*/);
    return to_buffer(msg, out, cap);
}

size_t Link::encode_statustext(uint8_t *out, size_t cap)
{
    mavlink_message_t msg = {};
    mavlink_msg_statustext_pack(kSysId, kCompId, &msg,
                                status_severity_[status_head_ % kStatusQueueLen],
                                status_text_[status_head_ % kStatusQueueLen], 0, 0);
    return to_buffer(msg, out, cap);
}

size_t Link::encode_param_value(uint16_t index, uint8_t *out, size_t cap)
{
    if (params_ == nullptr) {
        return 0;
    }
    const ParamTable::Entry *e = params_->at(index);
    if (e == nullptr) {
        return 0;
    }
    char param_id[16] = {};
    for (size_t i = 0; i < 16 && e->name[i] != '\0'; ++i) {
        param_id[i] = e->name[i];
    }
    mavlink_message_t msg = {};
    mavlink_msg_param_value_pack(kSysId, kCompId, &msg, param_id, *e->value,
                                 MAV_PARAM_TYPE_REAL32,
                                 static_cast<uint16_t>(params_->count()), index);
    return to_buffer(msg, out, cap);
}

size_t Link::to_buffer(const mavlink_message_t &msg, uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < frame_len(msg)) {
        return 0;
    }
    return mavlink_msg_to_send_buffer(out, &msg);
}

}  // namespace blimp::mavlink
