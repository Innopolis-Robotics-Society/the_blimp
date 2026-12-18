#include "core/rc/crsf.hpp"

namespace blimp::rc {

/* ==================== CRC8/DVB-S2 ==================== */

uint8_t crc8_dvb_s2_update(uint8_t crc, uint8_t byte)
{
    crc = static_cast<uint8_t>(crc ^ byte);
    for (int i = 0; i < 8; ++i) {
        crc = (crc & 0x80U) ? static_cast<uint8_t>((crc << 1) ^ 0xD5U)
                            : static_cast<uint8_t>(crc << 1);
    }
    return crc;
}

uint8_t crc8_dvb_s2(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc = crc8_dvb_s2_update(crc, data[i]);
    }
    return crc;
}

/* ==================== Декодеры ==================== */

bool decode_rc_channels(const uint8_t *payload, size_t len, RcChannels *out)
{
    if (payload == nullptr || out == nullptr || len != kRcChannelsPayloadLen) {
        return false;
    }

    // 22 байта -> буфер с нулевым хвостом: чтение 3 байт под 11-битный канал
    // не выходит за границы (последний канал — биты 165..175 из 22 байт).
    uint8_t p[kRcChannelsPayloadLen + 2] = {};
    for (size_t i = 0; i < kRcChannelsPayloadLen; ++i) {
        p[i] = payload[i];
    }

    for (size_t ch = 0; ch < RcChannels::kCount; ++ch) {
        const size_t bit = ch * 11;
        const uint32_t wide = static_cast<uint32_t>(p[bit / 8]) |
                              (static_cast<uint32_t>(p[bit / 8 + 1]) << 8) |
                              (static_cast<uint32_t>(p[bit / 8 + 2]) << 16);
        uint32_t raw = (wide >> (bit % 8)) & 0x7FFu;

        // Ограничение до штатного диапазона ручки (см. crsf.hpp) и отображение
        // в мкс с округлением до ближайшего: raw 172..1811 -> 988..2012.
        if (raw < kRcRawMin) {
            raw = kRcRawMin;
        }
        if (raw > kRcRawMax) {
            raw = kRcRawMax;
        }
        const uint32_t us =
            static_cast<uint32_t>(kRcUsMin) +
            ((raw - kRcRawMin) * (kRcUsMax - kRcUsMin) + (kRcRawMax - kRcRawMin) / 2) /
                (kRcRawMax - kRcRawMin);

        out->us[ch] = static_cast<uint16_t>(us);
        out->norm[ch] = static_cast<float>(static_cast<int32_t>(us) - 1500) / 512.0f;
    }
    return true;
}

bool decode_link_statistics(const uint8_t *payload, size_t len, LinkStatistics *out)
{
    if (payload == nullptr || out == nullptr || len != kLinkStatisticsPayloadLen) {
        return false;
    }
    out->uplink_rssi_1 = payload[0];
    out->uplink_rssi_2 = payload[1];
    out->uplink_lq = payload[2];
    out->uplink_snr = static_cast<int8_t>(payload[3]);
    out->active_antenna = payload[4];
    out->rf_mode = payload[5];
    out->uplink_tx_power = payload[6];
    out->downlink_rssi = payload[7];
    out->downlink_lq = payload[8];
    out->downlink_snr = static_cast<int8_t>(payload[9]);
    return true;
}

/* ==================== Потоковый парсер ==================== */

void Parser::reset()
{
    used_ = 0;
    frame_type_ = 0;
    payload_size_ = 0;
    stats_ = Stats{};
}

void Parser::consume(size_t n)
{
    if (n >= used_) {
        used_ = 0;
        return;
    }
    for (size_t i = 0; i < used_ - n; ++i) {
        buf_[i] = buf_[i + n];
    }
    used_ = static_cast<uint8_t>(used_ - n);
}

Parser::Event Parser::feed(uint8_t byte)
{
    ++stats_.bytes;
    if (used_ == sizeof(buf_)) {
        // Недостижимо при len <= kLenMax (кадр разбирается до переполнения),
        // но защищаемся: отбрасываем старейший байт и пере-синхронизируемся.
        consume(1);
    }
    buf_[used_++] = byte;
    return drain();
}

Parser::Event Parser::drain()
{
    Event worst = Event::None;  // приоритет ошибок: BadCrc > BadLength
    for (;;) {
        // 1. Мусор до sync-байта отбрасываем.
        size_t sync = 0;
        while (sync < used_ && buf_[sync] != kSyncByte) {
            ++sync;
        }
        if (sync > 0) {
            consume(sync);
        }
        if (used_ == 0) {
            return worst;
        }

        // 2. Ждём байт длины.
        if (used_ < 2) {
            return worst;
        }

        const uint8_t len = buf_[1];
        const size_t frame_size = 2u + len;
        if (len < kLenMin || len > kLenMax) {
            // Недопустимая длина: этот sync — мусор, ищем следующий.
            consume(1);
            ++stats_.length_errors;
            if (worst == Event::None) {
                worst = Event::BadLength;
            }
            continue;
        }

        // 3. Ждём кадр целиком (type + payload + crc).
        if (used_ < frame_size) {
            return worst;
        }

        // 4. Проверка CRC по type + payload.
        const uint8_t crc = crc8_dvb_s2(buf_ + 2, frame_size - 3);
        if (crc != buf_[frame_size - 1]) {
            // Сдвигаемся на байт и пере-сканируем: следующий sync мог быть
            // внутри отброшенного кадра (рассинхрон по длине/мусору).
            consume(1);
            ++stats_.crc_errors;
            worst = Event::BadCrc;
            continue;
        }

        // 5. Валидный кадр: копируем type + payload, буфер освобождаем.
        frame_type_ = buf_[2];
        payload_size_ = static_cast<uint8_t>(len - 2);
        for (size_t i = 0; i < payload_size_; ++i) {
            payload_[i] = buf_[3 + i];
        }
        consume(frame_size);
        ++stats_.frames_ok;
        return Event::FrameReady;
    }
}

}  // namespace blimp::rc
