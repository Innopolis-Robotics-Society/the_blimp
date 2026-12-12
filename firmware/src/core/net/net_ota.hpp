#pragma once

// blimpnet: перенос файлов / OTA (типы 0x30..0x32). Спецификация:
// docs/p2p-network.md. Чистое ядро: накопитель образа (порядок, лимиты,
// crc32) без флеша и HAL — запись делает вызывающий слой.
//
// Схема payload:
//   FILE_START (0x30): [0] ver u8 (=0); [1..4] size u32 LE; [5..8] crc32 u32 LE
//   FILE_CHUNK (0x31): [0..3] offset u32 LE; [4..] данные (1..235 Б)
//   FILE_END   (0x32): пустой; ответ тем же типом: [0] status u8; [1..4] u32 LE
//
// Надёжность — need_ack на каждый кадр (повторы ядра). Копии (src, seq)
// отсекаются дедупом до прикладного слоя; чанки идут строго по offset.
//
// Повторы на прикладном уровне (issue #22): повтор ядра с тем же seq
// приложению не виден (дедуп), поэтому для восстановления ПРОГРЕССА клиент
// повторяет чанк с НОВЫМ seq. Накопитель обязан быть идемпотентен:
// уже записанный чанк не пишется повторно (Status::Duplicate), а вызывающий
// слой отвечает ТЕКУЩИМ ПРОГРЕССОМ (written) — это же подтверждение для
// клиента (cumulative ACK). См. docs/p2p-network.md.

#include <cstddef>
#include <cstdint>

#include "core/net/net_types.hpp"

namespace blimp::net {

/* ==================== crc32 (zlib-совместимый) ==================== */

// Инкрементальный crc32 (полином 0xEDB88320; init 0xFFFFFFFF, final ^0xFFFFFFFF),
// совместим с zlib.crc32 на Python-стороне.
inline uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len)
{
    crc = ~crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

/* ==================== Payload FILE_* ==================== */

constexpr size_t kFileStartLen = 9;   // ver + size + crc32
constexpr uint8_t kFileProtoVer = 0;
constexpr size_t kFileChunkMaxData = kMaxPayload - 4;  // offset u32 + данные

inline size_t make_file_start(uint8_t *out, size_t cap, uint32_t size,
                              uint32_t crc32)
{
    if (out == nullptr || cap < kFileStartLen) {
        return 0;
    }
    out[0] = kFileProtoVer;
    for (int i = 0; i < 4; ++i) {
        out[1 + i] = static_cast<uint8_t>((size >> (8 * i)) & 0xFF);
        out[5 + i] = static_cast<uint8_t>((crc32 >> (8 * i)) & 0xFF);
    }
    return kFileStartLen;
}

inline bool parse_file_start(const uint8_t *data, size_t len, uint32_t &size,
                             uint32_t &crc32)
{
    if (data == nullptr || len != kFileStartLen || data[0] != kFileProtoVer) {
        return false;
    }
    size = 0;
    crc32 = 0;
    for (int i = 0; i < 4; ++i) {
        size |= static_cast<uint32_t>(data[1 + i]) << (8 * i);
        crc32 |= static_cast<uint32_t>(data[5 + i]) << (8 * i);
    }
    return true;
}

inline size_t make_file_chunk(uint8_t *out, size_t cap, uint32_t offset,
                              const uint8_t *payload, size_t payload_len)
{
    if (out == nullptr || payload == nullptr || payload_len == 0 ||
        payload_len > kFileChunkMaxData || cap < 4 + payload_len) {
        return 0;
    }
    for (int i = 0; i < 4; ++i) {
        out[i] = static_cast<uint8_t>((offset >> (8 * i)) & 0xFF);
    }
    for (size_t i = 0; i < payload_len; ++i) {
        out[4 + i] = payload[i];
    }
    return 4 + payload_len;
}

inline bool parse_file_chunk(const uint8_t *data, size_t len, uint32_t &offset,
                             const uint8_t *&payload, size_t &payload_len)
{
    if (data == nullptr || len <= 4 || len > kMaxPayload) {
        return false;
    }
    offset = 0;
    for (int i = 0; i < 4; ++i) {
        offset |= static_cast<uint32_t>(data[i]) << (8 * i);
    }
    payload = data + 4;
    payload_len = len - 4;
    return true;
}

// Ответ на FILE_END: [status u8][written u32 LE]; status 0 — успех.
inline size_t make_file_status(uint8_t *out, size_t cap, uint8_t status,
                               uint32_t written)
{
    if (out == nullptr || cap < 5) {
        return 0;
    }
    out[0] = status;
    for (int i = 0; i < 4; ++i) {
        out[1 + i] = static_cast<uint8_t>((written >> (8 * i)) & 0xFF);
    }
    return 5;
}

inline bool parse_file_status(const uint8_t *data, size_t len, uint8_t &status,
                              uint32_t &written)
{
    if (data == nullptr || len < 5) {
        return false;
    }
    status = data[0];
    written = 0;
    for (int i = 0; i < 4; ++i) {
        written |= static_cast<uint32_t>(data[1 + i]) << (8 * i);
    }
    return true;
}

/* ==================== Накопитель образа ==================== */

// Машина состояний приёма файла: порядок чанков, лимиты, итоговый crc32.
// Вызывающий слой пишет принятые байты во флеш/буфер по мере on_chunk().
class OtaAccumulator {
public:
    enum class Status : uint8_t {
        Ok = 0,
        ErrBusy = 1,     // уже идёт приём (повторный START)
        ErrState = 2,    // команда не в том состоянии (чанк без START и т.п.)
        ErrSize = 3,     // размер не в лимитах / превышение образа
        ErrOffset = 4,   // чанк не по порядку
        ErrCrc = 5,      // итоговый crc не сошёлся
        // Внутренний статус (в ответ НЕ кодируется): чанк уже записан —
        // ретрансмиссия, повторно не пишем; ответ — текущий прогресс.
        Duplicate = 6,
    };

    static constexpr uint32_t kMinImage = 0x1000;      // 4 КБ — не образ
    static constexpr uint32_t kMaxImage = 0x200000;    // 2 МБ — потолок OTA-слота

    // START: размер/контрольная сумма образа. Ok — приём начат.
    Status start(uint32_t size, uint32_t crc32)
    {
        if (active_) {
            return Status::ErrBusy;
        }
        if (size < kMinImage || size > kMaxImage) {
            return Status::ErrSize;
        }
        size_ = size;
        expect_crc_ = crc32;
        written_ = 0;
        crc_ = 0;
        ended_ = false;
        active_ = true;
        return Status::Ok;
    }

    // CHUNK: строго по offset (поток от одного источника). Ok — данные
    // накоплены (crc обновлён), вызывающий может писать их во флеш.
    // Повтор уже записанного чанка (offset+len <= written) — Duplicate,
    // без записи (клиент повторяет чанки, когда теряет ответ-прогресс).
    // Чанк с отступом не по порядку (дырка/частичное перекрытие) — ErrOffset:
    // вызывающий отвечает текущим прогрессом, НЕ рвёт сессию.
    Status chunk(uint32_t offset, const uint8_t *data, size_t len)
    {
        if (!active_) {
            return Status::ErrState;
        }
        if (data == nullptr || len == 0) {
            return Status::ErrSize;
        }
        if (offset < written_) {
            return (offset + len <= written_) ? Status::Duplicate
                                              : Status::ErrOffset;
        }
        if (offset != written_) {
            return Status::ErrOffset;
        }
        if (written_ + len > size_) {
            return Status::ErrSize;
        }
        crc_ = crc32_update(crc_, data, len);
        written_ += static_cast<uint32_t>(len);
        return Status::Ok;
    }

    // END: проверка полноты и контрольной суммы. Ok — образ цел,
    // можно переключать загрузку. Повторный END (клиент не получил ответ) —
    // ТОТ ЖЕ результат (идемпотентно), а не ErrState.
    Status end()
    {
        if (ended_) {
            return end_status_;
        }
        if (!active_) {
            return Status::ErrState;
        }
        active_ = false;
        ended_ = true;
        if (written_ != size_) {
            end_status_ = Status::ErrSize;
        } else {
            end_status_ = crc_ == expect_crc_ ? Status::Ok : Status::ErrCrc;
        }
        return end_status_;
    }

    // Аварийный сброс приёма (ошибка/таймаут).
    void abort()
    {
        active_ = false;
        ended_ = false;
        written_ = 0;
    }

    bool active() const { return active_; }
    uint32_t written() const { return written_; }
    uint32_t size() const { return size_; }
    uint32_t crc() const { return crc_; }

private:
    bool active_ = false;
    bool ended_ = false;          // END уже обработан (повтор — тот же ответ)
    Status end_status_ = Status::Ok;
    uint32_t size_ = 0;
    uint32_t expect_crc_ = 0;
    uint32_t written_ = 0;
    uint32_t crc_ = 0;
};

}  // namespace blimp::net
