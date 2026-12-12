#pragma once

// blimpnet: фрагментация и сборка больших сообщений (FILE_*/MISSION).
// Спецификация: docs/p2p-network.md.
//
// Сообщение длиннее kMaxPayload режется на фрагменты. Кадр-фрагмент:
//   - type = исходный тип сообщения, флаг fragment=1;
//   - payload = [type (исходный)][idx 0..total-1][total][chunk...].
// Не-последние чанки — строго kFragChunkSize байт; длина сообщения =
// (total-1)*kFragChunkSize + len(последнего чанка). Сборка идёт по ключу
// (src, type): в полёте допускается одно фрагментированное сообщение каждого
// типа от каждого src (v0-ограничение).
//
// Каждый фрагмент — обычный кадр: свой seq, свой ACK (need_ack), свой дедуп.

#include "core/net/net_codec.hpp"

namespace blimp::net {

// Заголовок фрагмента в payload кадра: [type][idx][total].
constexpr size_t kFragHeaderLen = 3;
constexpr size_t kFragChunkSize = kMaxPayload - kFragHeaderLen;  // 237
constexpr size_t kMaxFragments = 5;
constexpr size_t kMaxMessageLen = 1024;      // максимум собранного сообщения
constexpr uint32_t kReasmTimeoutMs = 5000;   // протухание неполной сборки

// Число фрагментов для сообщения длины len (> 0).
inline uint8_t frag_count(size_t len)
{
    return static_cast<uint8_t>((len + kFragChunkSize - 1) / kFragChunkSize);
}

// Формирует payload фрагмента idx (0..total-1) в out.
// Возвращает длину payload или 0: ошибка аргументов / cap мало.
inline size_t make_frag_payload(uint8_t type, const uint8_t *data, size_t len,
                                uint8_t idx, uint8_t *out, size_t cap)
{
    if (data == nullptr || len == 0 || len > kMaxMessageLen || out == nullptr) {
        return 0;
    }
    const uint8_t total = frag_count(len);
    if (idx >= total || total > kMaxFragments) {
        return 0;
    }
    const size_t offset = static_cast<size_t>(idx) * kFragChunkSize;
    size_t chunk = len - offset;
    if (chunk > kFragChunkSize) {
        chunk = kFragChunkSize;
    }
    if (cap < kFragHeaderLen + chunk) {
        return 0;
    }
    out[0] = type;
    out[1] = idx;
    out[2] = total;
    for (size_t i = 0; i < chunk; ++i) {
        out[kFragHeaderLen + i] = data[offset + i];
    }
    return kFragHeaderLen + chunk;
}

// Разобранный заголовок фрагмента (chunk указывает внутрь payload кадра).
struct FragHeader {
    uint8_t type = 0;
    uint8_t idx = 0;
    uint8_t total = 0;
    const uint8_t *chunk = nullptr;
    size_t chunk_len = 0;
};

// Разбирает payload кадра-фрагмента. false: не фрагмент, type в payload не
// совпадает с type кадра, несогласованные idx/total или длина чанка.
inline bool parse_frag_payload(const Frame &f, FragHeader *out)
{
    if (out == nullptr || !f.is_fragment() || f.len < kFragHeaderLen) {
        return false;
    }
    const uint8_t type = f.payload[0];
    const uint8_t idx = f.payload[1];
    const uint8_t total = f.payload[2];
    if (type != f.type || total == 0 || total > kMaxFragments || idx >= total) {
        return false;
    }
    const size_t chunk_len = static_cast<size_t>(f.len) - kFragHeaderLen;
    const bool is_last = (idx == total - 1);
    if (!is_last && chunk_len != kFragChunkSize) {
        return false;
    }
    if (is_last && chunk_len > kFragChunkSize) {
        return false;
    }
    out->type = type;
    out->idx = idx;
    out->total = total;
    out->chunk = &f.payload[kFragHeaderLen];
    out->chunk_len = chunk_len;
    return true;
}

// Сборщик фрагментов: фиксированные слоты (без динамической памяти).
class Reassembler {
public:
    static constexpr size_t kMaxSlots = 2;

    // Пуш кадра-фрагмента. true — сообщение собрано: забрать через message().
    // Указатель message().data валиден до следующего успешного push().
    bool push(const Frame &f, uint32_t now_ms)
    {
        FragHeader fh;
        if (!parse_frag_payload(f, &fh)) {
            ++stats_.dropped;
            return false;
        }
        const uint16_t msg_len = static_cast<uint16_t>(
            (static_cast<size_t>(fh.total) - 1) * kFragChunkSize + fh.chunk_len);
        if (msg_len > kMaxMessageLen) {
            ++stats_.dropped;
            return false;
        }

        Slot *slot = find(f.src, fh.type);
        if (slot != nullptr && slot->total != fh.total) {
            reset_slot(slot);  // конфликтующая серия — начинаем заново
            slot = nullptr;
        }
        if (slot == nullptr) {
            slot = alloc(f.src, fh.type);
            if (slot == nullptr) {
                ++stats_.dropped;
                return false;
            }
            slot->total = fh.total;
        }
        if ((slot->got_mask & bit(fh.idx)) != 0) {
            return false;  // дубликат фрагмента — тихо игнорируем
        }

        const size_t offset = static_cast<size_t>(fh.idx) * kFragChunkSize;
        for (size_t i = 0; i < fh.chunk_len; ++i) {
            slot->data[offset + i] = fh.chunk[i];
        }
        if (fh.idx == fh.total - 1) {
            slot->len = msg_len;
        }
        slot->got_mask = static_cast<uint8_t>(slot->got_mask | bit(fh.idx));
        slot->updated_ms = now_ms;

        const uint8_t full = static_cast<uint8_t>((1u << fh.total) - 1u);
        if (slot->got_mask != full) {
            return false;
        }

        message_.src = f.src;
        message_.dst = f.dst;
        message_.type = fh.type;
        message_.seq = f.seq;
        message_.version = f.version();
        message_.was_fragmented = true;
        message_.data = slot->data;
        message_.len = slot->len;
        reset_slot(slot);
        ++stats_.assembled;
        return true;
    }

    // Собранное сообщение (актуально после push() == true).
    const Message &message() const { return message_; }

    // Протухание неполных сборок.
    void tick(uint32_t now_ms)
    {
        for (size_t i = 0; i < kMaxSlots; ++i) {
            if (slots_[i].active &&
                now_ms - slots_[i].updated_ms > kReasmTimeoutMs) {
                reset_slot(&slots_[i]);
                ++stats_.dropped;
            }
        }
    }

    struct Stats {
        uint32_t assembled = 0;
        uint32_t dropped = 0;
    };
    const Stats &stats() const { return stats_; }

private:
    struct Slot {
        bool active = false;
        uint16_t src = 0;
        uint8_t type = 0;
        uint8_t total = 0;
        uint8_t got_mask = 0;
        uint16_t len = 0;
        uint32_t stamp = 0;       // порядок выделения (LRU-вытеснение)
        uint32_t updated_ms = 0;  // время последнего фрагмента (protухание)
        uint8_t data[kMaxMessageLen] = {};
    };

    static uint8_t bit(uint8_t idx) { return static_cast<uint8_t>(1u << idx); }

    Slot *find(uint16_t src, uint8_t type)
    {
        for (size_t i = 0; i < kMaxSlots; ++i) {
            if (slots_[i].active && slots_[i].src == src && slots_[i].type == type) {
                return &slots_[i];
            }
        }
        return nullptr;
    }

    Slot *alloc(uint16_t src, uint8_t type)
    {
        Slot *slot = nullptr;
        for (size_t i = 0; i < kMaxSlots; ++i) {
            if (!slots_[i].active) {
                slot = &slots_[i];
                break;
            }
        }
        if (slot == nullptr) {
            // Вытесняем самый старый (LRU по stamp).
            for (size_t i = 0; i < kMaxSlots; ++i) {
                if (slot == nullptr || slots_[i].stamp < slot->stamp) {
                    slot = &slots_[i];
                }
            }
            reset_slot(slot);
            ++stats_.dropped;
        }
        slot->active = true;
        slot->src = src;
        slot->type = type;
        slot->got_mask = 0;
        slot->len = 0;
        slot->stamp = ++stamp_;
        return slot;
    }

    static void reset_slot(Slot *slot)
    {
        slot->active = false;
        slot->got_mask = 0;
        slot->len = 0;
    }

    Slot slots_[kMaxSlots] = {};
    uint32_t stamp_ = 0;
    Message message_;
    Stats stats_;
};

}  // namespace blimp::net
