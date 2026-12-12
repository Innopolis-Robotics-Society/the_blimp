#pragma once

// Бортовой MAVLink-линк поверх сгенерированного стека (диалект blimp).
//
// Канал: ELRS-приёмник в MAVLink-режиме, UART 460800 8N1 (см.
// docs/protocol.md, ADR-0003). Приёмник шлёт в FC:
//   - RC_CHANNELS_OVERRIDE (16 каналов, 100 Гц) — ручки пульта;
//   - RADIO_STATUS (100 Гц) — качество радио и flow control (txbuf).
// FC отдаёт телеметрию: HEARTBEAT, SYS_STATUS, LOCAL_POSITION_NED,
// BLIMP_UWB_STATUS (диалект) — с рейт-планировщиком и flow control.
//
// SysID борта — BLIMP_SYSID, CompID — MAV_COMP_ID_AUTOPILOT1.
// Чистое ядро: без HAL/POSIX/stdio, без динамической памяти.

#include "core/mavlink/params.hpp"
#include "core/rc/crsf.hpp"

#include <cstddef>
#include <cstdint>

#include <blimp/mavlink.h>

namespace blimp::mavlink {

// Максимальный размер кадра MAVLink 2 без подписи (12 служебных + 255 + 2 CRC).
// Буферы под encode_* должны быть не меньше этого размера.
constexpr size_t kMaxFrameLen = 269;

// Кадр MAVLink 2 (максимальный, с блоком подписи) — для буферов парсинга.
constexpr size_t kMaxSignedFrameLen = 280;

// Статус радиолинка из RADIO_STATUS (шлёт ELRS-приёмник).
struct RadioStatus {
    uint8_t rssi = 0;      // уровень сигнала (устройство-источник)
    uint8_t remrssi = 0;   // уровень сигнала на удалённой стороне
    uint8_t txbuf = 100;   // [%] свободного TX-буфера приёмника — flow control
    uint8_t noise = 0;     // фоновый шум
    uint8_t remnoise = 0;  // фоновый шум на удалённой стороне
    uint16_t rxerrors = 0; // ошибки приёма радио (с загрузки)
    uint16_t fixed = 0;    // исправлено пакетов (с загрузки)
    bool valid = false;    // был ли хоть один принятый RADIO_STATUS
};

// События разбора входящего потока (маска: за один вызов parse() может
// прийти несколько сообщений).
enum class Event : uint8_t {
    None = 0,
    RcChannels = 1u << 0,       // RC_CHANNELS_OVERRIDE принят, rc() обновлён
    RadioStatus = 1u << 1,      // RADIO_STATUS принят, radio() обновлён
    Reboot = 1u << 2,           // MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN (param1=1)
    RebootBootloader = 1u << 3, // то же, param1=3: остаться в bootloader (DFU)
};

constexpr Event operator|(Event a, Event b)
{
    return static_cast<Event>(static_cast<uint8_t>(a) | static_cast<uint8_t>(b));
}

constexpr Event &operator|=(Event &a, Event b)
{
    a = a | b;
    return a;
}

constexpr bool has(Event set, Event flag)
{
    return (static_cast<uint8_t>(set) & static_cast<uint8_t>(flag)) != 0;
}

// Данные исходящей телеметрии (заполняет интеграционный слой, main.cpp).
struct Telemetry {
    // HEARTBEAT: живость/режим.
    uint32_t uptime_s = 0;
    bool armed = false;

    // SYS_STATUS: АКБ (мВ; 0 — нет данных).
    uint16_t battery_mv = 0;

    // SYS_STATUS: биты MAV_SYS_STATUS_SENSOR_* — что прошивка обслуживает
    // (present/enabled) и что сейчас исправно (health). Флаги ошибок
    // драйверов/связи — в health.
    uint32_t sensors_present = 0;
    uint32_t sensors_enabled = 0;
    uint32_t sensors_health = 0;

    // LOCAL_POSITION_NED: оценка состояния (NED, м/м·с⁻¹).
    uint32_t time_boot_ms = 0;
    float position_m[3] = {0.0f, 0.0f, 0.0f};
    float velocity_mps[3] = {0.0f, 0.0f, 0.0f};

    // ATTITUDE: ориентация (Эйлер ZYX, рад) и угловые скорости корпуса (рад/с).
    float attitude_rad[3] = {0.0f, 0.0f, 0.0f};
    float attitude_rate_rps[3] = {0.0f, 0.0f, 0.0f};

    // RC_CHANNELS: эхо принятых ручек (мкс) — «стик-эхо», видно в GCS.
    uint16_t rc_us[rc::RcChannels::kCount] = {0};

    // SERVO_OUTPUT_RAW: тяга моторов (сырые значения DShot 0..2047) — видно
    // в GCS, что реально уходит на регуляторы (отладка стенда).
    uint16_t motor_dshot[4] = {0, 0, 0, 0};

    // BLIMP_UWB_STATUS: сырой UWB-сэмпл (диалект).
    uint64_t time_us = 0;
    float uwb_m[3] = {0.0f, 0.0f, 0.0f};
    uint16_t uwb_age_ms = 0;
    uint8_t uwb_quality = 0;
    bool uwb_valid = false;
};

class Link {
public:
    Link();

    /* ==================== Приём ==================== */

    // Источник байтов: у КАЖДОГО источника свой автомат разбора — потоки
    // рвутся в любом месте, и общий автомат терял кадры (чужие байты
    // вставали внутрь кадра, разобранного наполовину, — CRC падал).
    // Radio — ELRS/CRSF, Usb — USB CDC, Net — blimpnet-мост (uart2 ↔ esp1):
    // три независимых потока — три независимых автомата (rx_).
    enum class Source : uint8_t { Radio = 0, Usb = 1, Net = 2 };

    // Скармливает кусок байтов из источника; поток может быть разорван между
    // вызовами (кадры собираются из фрагментов). Возвращает маску событий:
    // rc()/radio() обновляются соответственно.
    Event parse(const uint8_t *data, size_t len, Source src = Source::Radio);

    // Последние принятые ручки (16 каналов: us [988..2012], norm [-1..1]).
    // Значения RC_CHANNELS_OVERRIDE вне рабочего диапазона (0, 65534, 65535 —
    // ignore/release по спеке MAVLink) не меняют прежнее значение канала.
    const rc::RcChannels &rc() const { return rc_; }

    // Последний принятый статус радиолинка (flow control — radio().txbuf).
    const RadioStatus &radio() const { return radio_; }

    // Можно ли писать в РАДИО прямо сейчас (его буфер не переполнен).
    // Это flow control для радиоканала: при переполнении запись в radio
    // пропускается (кадр теряется для радио), но телеметрия для USB идёт
    // всегда — раньше пауза радио морозила ВСЮ телеметрию и USB молчал.
    bool radio_tx_allowed() const;

    // Диагностика в STATUSTEXT (severity — MAV_SEVERITY_*): фиксированная
    // очередь без динамической памяти; при переполнении новое сообщение
    // отбрасывается. Отправляется encode_due() с приоритетом над периодикой.
    void log_status(uint8_t severity, const char *text);

    // Таблица параметров FC (стандартный протокол MAVLink PARAM_*: ADR-0005,
    // одинаково достижим через USB и blimpnet). nullptr — параметры не
    // обслуживаются (запросы игнорируются). Хранение — RAM (см. params.hpp).
    void set_params(ParamTable *table) { params_ = table; }

    /* ==================== Передача ==================== */

    // Кодирует ровно одно сообщение телеметрии, «должное» по рейт-планировщику
    // (приоритет: COMMAND_ACK → STATUSTEXT → HEARTBEAT → SYS_STATUS →
    // LOCAL_POSITION_NED → BLIMP_UWB_STATUS → ATTITUDE; периоды —
    // BLIMP_*_PERIOD_MS в blimp_config.h). Возвращает число записанных байт (0 — нечего отправлять,
    // буфер мал либо flow control по radio().txbuf запрещает отправку).
    // Вызывать на каждом тике суперцикла.
    size_t encode_due(uint32_t now_ms, const Telemetry &t, uint8_t *out, size_t cap);

private:
    enum : uint8_t {
        kHeartbeat = 0, kSysStatus = 1, kLocalPosition = 2, kUwbStatus = 3,
        kAttitude = 4, kRcChannels = 5, kServoOutput = 6, kMsgKinds = 7
    };

    // Применяет RC_CHANNELS_OVERRIDE к rc_ (ignore/release — прежнее значение).
    void apply_rc_override(const mavlink_rc_channels_override_t &o);

    // COMMAND_LONG: MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN (событие) и прочие
    // команды — наружу. Всегда ставит COMMAND_ACK в очередь отправки.
    Event handle_command_long(const mavlink_command_long_t &c);

    // PARAM_*: PARAM_REQUEST_LIST — потоковая выдача всех PARAM_VALUE;
    // PARAM_REQUEST_READ — один PARAM_VALUE (по индексу/имени); PARAM_SET —
    // запись (с зажимом диапазона) + PARAM_VALUE-эхо. Неизвестное имя на
    // READ молчит (по спеке), на SET молчит тоже.
    void handle_param_request_read(const mavlink_param_request_read_t &r);
    void handle_param_set(const mavlink_param_set_t &s);

    // Кодирование отдельных сообщений; возвращает число байт (0 — cap мал).
    size_t encode_heartbeat(const Telemetry &t, uint8_t *out, size_t cap);
    size_t encode_sys_status(const Telemetry &t, uint8_t *out, size_t cap);
    size_t encode_local_position(const Telemetry &t, uint8_t *out, size_t cap);
    size_t encode_attitude(const Telemetry &t, uint8_t *out, size_t cap);
    size_t encode_rc_channels(const Telemetry &t, uint8_t *out, size_t cap);
    size_t encode_servo_output(const Telemetry &t, uint8_t *out, size_t cap);
    size_t encode_uwb_status(const Telemetry &t, uint8_t *out, size_t cap);
    size_t encode_command_ack(uint8_t *out, size_t cap);
    size_t encode_statustext(uint8_t *out, size_t cap);
    size_t encode_param_value(uint16_t index, uint8_t *out, size_t cap);

    // Сериализация: 0 при cap < kMaxFrameLen.
    size_t to_buffer(const mavlink_message_t &msg, uint8_t *out, size_t cap);

    // Планировщик: сообщение «должно», если ещё не шлётся либо прошёл период.
    bool due(uint8_t kind, uint32_t now_ms) const;

    // Состояние парсера MAVLink 2 — ПО ОДНОМУ НА ИСТОЧНИК (см. Source).
    struct ParserState {
        mavlink_message_t msg = {};
        mavlink_status_t status = {};
    };
    ParserState rx_[3];  // Radio, Usb, Net

    rc::RcChannels rc_ = {};
    RadioStatus radio_ = {};

    // Рейт-планировщик.
    uint32_t last_ms_[kMsgKinds] = {0, 0, 0, 0, 0, 0, 0};
    bool sent_[kMsgKinds] = {false, false, false, false, false, false, false};

    // Ответ на последний COMMAND_LONG (один на очередь, без дин. памяти).
    bool ack_pending_ = false;
    uint16_t ack_command_ = 0;
    uint8_t ack_result_ = 0;

    // Параметры (PARAM_*): одиночный ответ + потоковая выдача списка.
    ParamTable *params_ = nullptr;
    bool param_value_pending_ = false;  // одиночный PARAM_VALUE (READ/SET)
    uint16_t param_value_index_ = 0;
    bool param_list_active_ = false;    // PARAM_REQUEST_LIST в процессе
    uint16_t param_list_index_ = 0;

    // Очередь STATUSTEXT (диагностика).
    static constexpr size_t kStatusQueueLen = 4;
    static constexpr size_t kStatusTextLen = 50;  // по спеке STATUSTEXT
    char status_text_[kStatusQueueLen][kStatusTextLen] = {};
    uint8_t status_severity_[kStatusQueueLen] = {};
    uint8_t status_head_ = 0;
    uint8_t status_tail_ = 0;
    uint32_t status_dropped_ = 0;

    // Flow control по txbuf: стоп ниже BLIMP_TXBUF_PAUSE_PCT, возобновление от
    // BLIMP_TXBUF_RESUME_PCT (гистерезис). Без RADIO_STATUS отправляем всегда.
};

}  // namespace blimp::mavlink
