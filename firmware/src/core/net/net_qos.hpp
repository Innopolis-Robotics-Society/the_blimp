#pragma once

// blimpnet: QoS v1 — классы трафика и TX-очередь с приоритетами.
// Спецификация: docs/p2p-network.md (раздел «QoS/приоритеты»).
//
// Классы (TrafficClass, см. net_types.hpp): kBulk (OTA/файлы/логи) <
// kTelemetry < kCommand (RC/команды/RPC) < kCritical (ACK). Класс кадра на
// проводе v1 — биты [3..2] ver/flags; для v0-кадров выводится из типа
// (class_of_type) — классификация одинакова на всех хопах.
//
// TxQueue — фиксированный пул kCapacity слотов под уже закодированные кадры
// (транспорт жуёт кадры из очереди позже: бэкпрешер transmit()->false).
// Выдача — строгий приоритет классов (Critical > Command > Telemetry > Bulk),
// внутри класса — FIFO. Перегрузка (пул полон): вытесняется самый старый кадр
// самого НИЗКОГО класса строго ниже входящего (Bulk первым); вытеснять некого
// (в системе только классы >= входящего) — дропается входящий кадр.
//
// Чистое ядро: без HAL/динамики; буферы фиксированные.

#include "core/net/net_types.hpp"

namespace blimp::net {

// Класс кадра по его проводным байтам ([1]=ver/flags, [7]/[9]=type).
inline TrafficClass class_of_frame(const uint8_t *frame, size_t len)
{
    if (frame == nullptr || len < kHeaderLen) {
        return kBulk;
    }
    const uint8_t ver =
        static_cast<uint8_t>((frame[kOffVerFlags] & kVersionMask) >> kVersionShift);
    if (ver == kProtoVersion1) {
        return static_cast<TrafficClass>((frame[kOffVerFlags] & kClassMask) >>
                                         kFlagClassShift);
    }
    return class_of_type(frame[kOffType]);
}

// Пул исходящих кадров с приоритетной выдачей и дисциплиной дропов.
class TxQueue {
public:
    // Слотов на все классы. 8 — сглаживание занятости транспорта без
    // заметного роста статической памяти (8*255 Б буферов).
    static constexpr size_t kCapacity = 8;

    // Постановка кадра. false — кадр отброшен (перегрузка: вытеснить некого).
    bool push(TrafficClass cls, const uint8_t *frame, size_t len)
    {
        if (frame == nullptr || len == 0 || len > kMaxFrameLen) {
            return false;
        }
        if (used_ == kCapacity) {
            const int victim = pick_victim(cls);
            if (victim < 0) {
                ++dropped_[idx(cls)];
                return false;
            }
            ++dropped_[idx(slots_[victim].cls)];
            slots_[victim].used = false;
            --used_;
        }
        Slot *s = free_slot();
        if (s == nullptr) {  // недостижимо (место освобождено выше)
            ++dropped_[idx(cls)];
            return false;
        }
        s->used = true;
        s->cls = cls;
        s->seq = next_seq_++;
        s->len = static_cast<uint8_t>(len);
        for (size_t i = 0; i < len; ++i) {
            s->data[i] = frame[i];
        }
        ++used_;
        return true;
    }

    // Следующий кадр: строгий приоритет (Critical > Command > Telemetry >
    // Bulk), внутри класса — FIFO (по seq). false — очередь пуста.
    bool pop(uint8_t *out, size_t cap, size_t &len, TrafficClass &cls)
    {
        const Slot *best = nullptr;
        for (size_t i = 0; i < kCapacity; ++i) {
            const Slot &s = slots_[i];
            if (!s.used) {
                continue;
            }
            if (best == nullptr || s.cls > best->cls ||
                (s.cls == best->cls && s.seq < best->seq)) {
                best = &s;
            }
        }
        if (best == nullptr) {
            return false;
        }
        if (out == nullptr || cap < best->len) {
            return false;
        }
        for (size_t i = 0; i < best->len; ++i) {
            out[i] = best->data[i];
        }
        len = best->len;
        cls = best->cls;
        last_seq_ = best->seq;
        slots_[static_cast<size_t>(best - slots_)].used = false;
        --used_;
        return true;
    }

    // Возврат кадра в очередь со СТАРЫМ seq (бэкпрешер транспорта): порядок
    // внутри класса сохраняется точно. Правило: restore — только кадр из
    // последнего успешного pop(). false — некуда (считается дропом).
    bool restore(TrafficClass cls, const uint8_t *frame, size_t len)
    {
        if (frame == nullptr || len == 0 || len > kMaxFrameLen) {
            return false;
        }
        if (used_ == kCapacity) {
            ++dropped_[idx(cls)];
            return false;
        }
        Slot *s = free_slot();
        if (s == nullptr) {
            ++dropped_[idx(cls)];
            return false;
        }
        s->used = true;
        s->cls = cls;
        s->seq = last_seq_;
        s->len = static_cast<uint8_t>(len);
        for (size_t i = 0; i < len; ++i) {
            s->data[i] = frame[i];
        }
        ++used_;
        return true;
    }

    size_t size() const { return used_; }

    size_t size(TrafficClass cls) const
    {
        size_t n = 0;
        for (size_t i = 0; i < kCapacity; ++i) {
            if (slots_[i].used && slots_[i].cls == cls) {
                ++n;
            }
        }
        return n;
    }

    uint32_t dropped() const
    {
        uint32_t n = 0;
        for (size_t c = 0; c < 4; ++c) {
            n += dropped_[c];
        }
        return n;
    }

    uint32_t dropped(TrafficClass cls) const { return dropped_[idx(cls)]; }

    void clear() { *this = TxQueue{}; }

private:
    struct Slot {
        bool used = false;
        TrafficClass cls = kBulk;
        uint32_t seq = 0;
        uint8_t len = 0;
        uint8_t data[kMaxFrameLen] = {};
    };

    static constexpr size_t idx(TrafficClass cls)
    {
        return static_cast<size_t>(cls) & 0x03u;
    }

    Slot *free_slot()
    {
        for (size_t i = 0; i < kCapacity; ++i) {
            if (!slots_[i].used) {
                return &slots_[i];
            }
        }
        return nullptr;
    }

    // Самый старый кадр самого низкого класса строго ниже входящего;
    // если такого нет — -1 (вытеснять некого).
    int pick_victim(TrafficClass cls) const
    {
        int victim = -1;
        for (size_t i = 0; i < kCapacity; ++i) {
            const Slot &s = slots_[i];
            if (!s.used || s.cls >= cls) {
                continue;
            }
            if (victim < 0 || s.cls < slots_[victim].cls ||
                (s.cls == slots_[victim].cls && s.seq < slots_[victim].seq)) {
                victim = static_cast<int>(i);
            }
        }
        return victim;
    }

    Slot slots_[kCapacity];
    uint32_t dropped_[4] = {};
    uint32_t next_seq_ = 0;
    uint32_t last_seq_ = 0;
    size_t used_ = 0;
};

}  // namespace blimp::net
