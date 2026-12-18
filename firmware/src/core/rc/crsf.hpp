#pragma once

#include <cstddef>
#include <cstdint>

// CRSF (Crossfire / ExpressLRS): протокол приёмника RC-управления.
// Чистое ядро: без HAL/POSIX/stdio, без динамической памяти.
//
// Формат кадра (байты в потоке):
//   [0xC8 sync][len][type][payload...][crc8]
//   len  = длина(type + payload + crc8), допустимо 2..62 (весь кадр <= 64 байт);
//   crc8 = CRC8/DVB-S2 (poly 0xD5, init 0x00) по type + payload.
//
// Потоковый парсер (Parser) устойчив к мусору и рассинхрону: после ошибки
// CRC/длины ищет следующий sync-байт, в том числе внутри отброшенного кадра.
// Буфер фиксированный (на один кадр), аллокаций нет.

namespace blimp::rc {

/* ==================== Константы кадра ==================== */

constexpr uint8_t kSyncByte = 0xC8;
constexpr uint8_t kLenMin = 2;   // минимум: type + crc
constexpr uint8_t kLenMax = 62;  // максимум CRSF: 64 байта с sync + len

// Типы кадров (подмножество, нужное борту).
constexpr uint8_t kFrameTypeLinkStatistics = 0x14;
constexpr uint8_t kFrameTypeRcChannels = 0x16;

/* ==================== CRC8/DVB-S2 ==================== */

// Побайтное обновление (для потокового подсчёта): crc = update(crc, byte).
uint8_t crc8_dvb_s2_update(uint8_t crc, uint8_t byte);

// CRC по буферу (init 0x00).
uint8_t crc8_dvb_s2(const uint8_t *data, size_t len);

/* ==================== RC-каналы (кадр 0x16) ==================== */

// Payload кадра 0x16: 16 каналов x 11 бит, packed little-endian, 22 байта.
// Значение канала raw: 0..2047; штатный диапазон ручки — 172..1811.
//
// Выход декодера:
//   us[]   — ширина импульса, мкс, [988..2012]: линейное отображение
//            raw 172..1811 -> 988..2012 (как в Betaflight/EdgeTX), значения
//            raw вне диапазона ограничиваются (clamp);
//   norm[] — нормализованные [-1..1] = (us - 1500) / 512.
//
// Throttle (канал 3) — та же шкала [-1..1]: -1 = минимум газа (988 мкс),
// +1 = максимум (2012 мкс). Отдельной шкалы [0..1] для газа нет: все каналы
// единообразны, пересчёт в нужную шкалу делает потребитель (control).
struct RcChannels {
    static constexpr size_t kCount = 16;
    uint16_t us[kCount];  // мкс, [988..2012]
    float norm[kCount];   // [-1..1]
};

// Диапазоны преобразования raw -> us (см. док выше).
constexpr uint16_t kRcRawMin = 172;
constexpr uint16_t kRcRawMax = 1811;
constexpr uint16_t kRcUsMin = 988;
constexpr uint16_t kRcUsMax = 2012;

constexpr uint8_t kRcChannelsPayloadLen = 22;

// Декодирует payload кадра 0x16 в каналы.
// true — успех; false — len != 22 (out не изменяется).
bool decode_rc_channels(const uint8_t *payload, size_t len, RcChannels *out);

/* ==================== Link statistics (кадр 0x14) ==================== */

// Статистика радиоканала (payload кадра 0x14, ровно 10 байт).
// RSSI кодируется положительным числом = |dBm| (как в CRSF).
struct LinkStatistics {
    uint8_t uplink_rssi_1;   // RSSI антенны 1, |dBm|
    uint8_t uplink_rssi_2;   // RSSI антенны 2, |dBm|
    uint8_t uplink_lq;       // Link Quality uplink, % (0..100)
    int8_t uplink_snr;       // SNR uplink, дБ
    uint8_t active_antenna;  // 0/1
    uint8_t rf_mode;         // режим радио (0/1/2)
    uint8_t uplink_tx_power; // индекс мощности передатчика пульта
    uint8_t downlink_rssi;   // RSSI telemetry, |dBm|
    uint8_t downlink_lq;     // Link Quality telemetry, %
    int8_t downlink_snr;     // SNR telemetry, дБ
};

constexpr uint8_t kLinkStatisticsPayloadLen = 10;

// Декодирует payload кадра 0x14. true — успех; false — len != 10 (out не трогается).
bool decode_link_statistics(const uint8_t *payload, size_t len, LinkStatistics *out);

/* ==================== Потоковый парсер ==================== */

class Parser {
public:
    enum class Event : uint8_t {
        None,        // байт принят, ничего существенного
        FrameReady,  // готов валидный кадр (см. frame_type()/payload())
        BadLength,   // отброшен кадр с недопустимой длиной
        BadCrc,      // отброшен кадр с неверной CRC
    };

    // Подаёт один байт потока. Возвращает главное событие за этот байт
    // (приоритет: FrameReady > BadCrc > BadLength > None). Все ошибки и кадры
    // дополнительно считаются в stats(), даже если за один байт произошло
    // несколько событий.
    Event feed(uint8_t byte);

    // Готовый кадр (актуален после Event::FrameReady, до следующего кадра).
    uint8_t frame_type() const { return frame_type_; }
    const uint8_t *payload() const { return payload_; }
    size_t payload_size() const { return payload_size_; }

    // Счётчики потока (для телеметрии/отладки и тестов).
    struct Stats {
        uint32_t bytes = 0;         // байт подано
        uint32_t frames_ok = 0;     // валидных кадров принято
        uint32_t crc_errors = 0;    // отброшено по CRC
        uint32_t length_errors = 0; // отброшено по длине
    };
    const Stats &stats() const { return stats_; }

    // Полный сброс: состояние парсера + статистика.
    void reset();

private:
    // Разбор накопленного буфера; может вернуть кадр и/или ошибку.
    Event drain();
    // Сдвиг буфера на n байт влево (отбрасывает обработанные байты).
    void consume(size_t n);

    // Буфер текущего кадра-кандидата: sync + len + type + payload + crc.
    uint8_t buf_[2u + kLenMax] = {};
    uint8_t used_ = 0;

    // Копия type + payload готового кадра.
    uint8_t frame_type_ = 0;
    uint8_t payload_[kLenMax - 2] = {};
    uint8_t payload_size_ = 0;

    Stats stats_{};
};

}  // namespace blimp::rc
