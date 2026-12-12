#pragma once

// blimpnet: роутер — flood+дедупликация, ACK/повторы, фрагментация, соседи;
// v1 — next-hop маршрутизация и QoS-очередь. Спецификация: docs/p2p-network.md.
//
// Модель сети v0: flood-маршрутизация (без таблиц маршрутов). Кадр с
// dst != свой форвардится всем соседям с ttl-1; копия (src, seq) приложению не
// доставляется и по умолчанию не ретранслируется. Исключение для надёжности:
// повтор кадра с need_ack форвардится и пере-ACK'ается, иначе ретрансмиссия
// отправителя не пройдёт через дедуп-реле и multi-hop доставка с потерями
// сломается.
//
// v1 (NetConfig::proto_version = 1): unicast-кадры идут по таблице маршрутов
// (net_route.hpp): кадр адресуется next-hop'у (поле next_hop кадра), реле
// форвардит только кадры, адресованные ему (next_hop == свой id); без
// маршрута — flood-fallback (next_hop = 0xFFFF, семантика v0). TTL и дедуп
// остаются защитой от петель. ACK идут в версии запроса. QoS: TX-очередь
// с приоритетами (net_qos.hpp) при NetConfig::use_tx_queue.
//
// Надёжность: need_ack -> получатель шлёт ACK (эхо seq); отправитель повторяет
// до ACK (по умолчанию 3 передачи x 500 мс). Свойства Transport::transmit:
// буфер кадра действителен только на время вызова.
//
// API под обе стороны: FC-прошивка (UART: on_bytes) и ESP (ESP-NOW: on_frame).
// Чистое ядро: без HAL/POSIX/stdio, без динамической памяти.

#include "core/net/net_codec.hpp"
#include "core/net/net_frag.hpp"
#include "core/net/net_qos.hpp"
#include "core/net/net_route.hpp"
#include "core/net/net_transport.hpp"

namespace blimp::net {

// Протухание соседей по умолчанию: без HELLO дольше этого времени сосед
// удаляется из таблицы (см. NetConfig::neighbor_timeout_ms). Требование
// стенда: потеря соседа — не более 500 мс.
constexpr uint32_t kNeighborTimeoutDefaultMs = 400;

// Маршрутов в рекламации HELLO v1 (payload: 4 + 3*count <= 240).
constexpr size_t kMaxAdvertisedRoutes = 8;

// Конфигурация узла (в прошивке — из blimp_config.h, интеграционный слой).
struct NetConfig {
    uint16_t node_id = kNodeBroadcast;  // уникален в сети (не 0xFFFF!)
    uint8_t ttl = 8;                    // стартовый TTL исходящих кадров
    uint8_t ack_attempts = 3;           // всего передач кадра с need_ack (>=1)
    uint32_t ack_timeout_ms = 500;      // пауза между повторами
    uint32_t neighbor_timeout_ms = kNeighborTimeoutDefaultMs;  // протухание соседей
    // Стартовое значение seq: после ребута счётчик начинается сначала, и
    // новые кадры совпадают со старыми (src, seq) в дедуп-кеше соседей —
    // задаём случайное (на железе — из RNG). На хосте по умолчанию 0.
    uint16_t seq_start = 0;
    // Версия протокола исходящих кадров (0 — v0, 1 — v1: next-hop, QoS-биты,
    // HELLO с рекламацией маршрутов). Приём всегда принимает v0 и v1.
    uint8_t proto_version = kProtoVersion0;
    // QoS: исходящие кадры идут через приоритетную TX-очередь (net_qos.hpp);
    // при перегрузке первым дропается Bulk. По умолчанию выключено (v0).
    bool use_tx_queue = false;
};

class Router {
public:
    static constexpr size_t kMaxPending = 8;       // кадры, ожидающие ACK
    static constexpr size_t kMaxNeighbors = 16;    // таблица соседей (HELLO)
    static constexpr size_t kDedupCacheSize = 32;  // кеш (src, seq)

    // Обработчик доставки приложению. Message.data валиден только на время
    // вызова (копируйте при необходимости).
    using DeliverFn = void (*)(void *ctx, const Message &msg);

    Router(const NetConfig &cfg, Transport &transport)
        : cfg_(cfg), transport_(transport)
    {
        seq_ = cfg.seq_start == kSeqInvalid ? 0 : cfg.seq_start;
    }

    /* ==================== Передача ==================== */

    // Отправляет сообщение (len <= 240) всем соседям (flood), в v1 — по
    // таблице маршрутов (next_hop кадра; без маршрута — flood-fallback).
    // need_ack: кадр повторяется до ACK (3 x 500 мс по умолчанию); для
    // broadcast need_ack игнорируется (ACK'али бы все получатели).
    // version: kProtoVersionAuto — из NetConfig::proto_version; явная версия —
    // ответ в версии запроса (см. Message::version).
    // Возвращает seq кадра или kSeqInvalid (нет места в очереди ACK/длина).
    uint16_t send(uint16_t dst, uint8_t type, const uint8_t *payload, size_t len,
                  bool need_ack = false, uint8_t version = kProtoVersionAuto)
    {
        if (len > kMaxPayload || (payload == nullptr && len > 0)) {
            return kSeqInvalid;
        }
        const bool ack = need_ack && dst != kNodeBroadcast;
        if (ack && free_pending() == 0) {
            ++stats_.send_failed;
            return kSeqInvalid;
        }
        Frame f;
        f.src = cfg_.node_id;
        f.dst = dst;
        f.ttl = cfg_.ttl;
        f.type = type;
        f.seq = take_seq();
        f.len = static_cast<uint8_t>(len);
        for (size_t i = 0; i < len; ++i) {
            f.payload[i] = payload[i];
        }
        f.set_need_ack(ack);
        fill_v1(f, dst, version);
        uint8_t buf[kMaxFrameLen];
        const size_t n = encode_frame(f, buf, sizeof buf);
        if (n == 0) {
            ++stats_.send_failed;  // версия 2..3 / отказ кодирования
            return kSeqInvalid;
        }
        if (ack) {
            start_pending(dst, f.seq, buf, n);
        }
        transmit(buf, n);
        return f.seq;
    }

    // Длинное сообщение (до kMaxMessageLen байт): режется на фрагменты
    // (docs/p2p-network.md). need_ack — каждый фрагмент со своим ACK.
    // Возвращает seq последнего фрагмента или kSeqInvalid (не влезло/нет
    // места под ACK). При len <= 240 эквивалентна send().
    uint16_t send_long(uint16_t dst, uint8_t type, const uint8_t *payload,
                       size_t len, bool need_ack = false,
                       uint8_t version = kProtoVersionAuto)
    {
        if (len <= kMaxPayload) {
            return send(dst, type, payload, len, need_ack, version);
        }
        if (payload == nullptr || len > kMaxMessageLen) {
            return kSeqInvalid;
        }
        const uint8_t total = frag_count(len);
        if (total > kMaxFragments) {
            return kSeqInvalid;
        }
        const bool ack = need_ack && dst != kNodeBroadcast;
        if (ack && free_pending() < total) {
            ++stats_.send_failed;
            return kSeqInvalid;
        }
        uint16_t last_seq = kSeqInvalid;
        for (uint8_t i = 0; i < total; ++i) {
            Frame f;
            f.src = cfg_.node_id;
            f.dst = dst;
            f.ttl = cfg_.ttl;
            f.type = type;
            f.seq = take_seq();
            f.set_need_ack(ack);
            f.set_fragment(true);
            fill_v1(f, dst, version);
            const size_t n = make_frag_payload(type, payload, len, i, f.payload,
                                               kMaxPayload);
            if (n == 0) {
                ++stats_.send_failed;
                return kSeqInvalid;
            }
            f.len = static_cast<uint8_t>(n);
            uint8_t buf[kMaxFrameLen];
            const size_t frame_len = encode_frame(f, buf, sizeof buf);
            if (frame_len == 0) {
                ++stats_.send_failed;  // версия 2..3 / отказ кодирования
                return kSeqInvalid;
            }
            if (ack) {
                start_pending(dst, f.seq, buf, frame_len);
            }
            transmit(buf, frame_len);
            ++stats_.frag_sent;
            last_seq = f.seq;
        }
        return last_seq;
    }

    // HELLO (broadcast): «я тут, моя роль/версия». В v1 HELLO несёт рекламацию
    // маршрутов (dst, cost) — соседи строят таблицы next-hop (net_route.hpp).
    // Соседи запоминаются в таблице (neighbor_count()/neighbor()).
    uint16_t send_hello(uint8_t role, uint8_t app_ver)
    {
        const uint8_t version = resolved_version(kProtoVersionAuto);
        uint8_t payload[kMaxPayload];
        size_t n = 2;
        payload[0] = role;
        payload[1] = app_ver;
        if (version == kProtoVersion1) {
            // Схема HELLO v1: [role][app_ver][ver=1][count][(dst u16 LE, cost)].
            // Реклама — только ПРЯМЫЕ маршруты (cost == 1): горизонт
            // маршрутизации — 2 хопа, петли DV исключены конструктивно
            // (см. docs/p2p-network.md, «next-hop маршрутизация»).
            payload[2] = kProtoVersion1;
            size_t written = 0;
            for (size_t i = 0;
                 i < RouteTable::kMaxRoutes && written < kMaxAdvertisedRoutes;
                 ++i) {
                uint16_t dst = 0;
                uint16_t nh = 0;
                uint8_t cost = 0;
                if (!routes_.route(i, dst, nh, cost)) {
                    break;
                }
                if (cost != 1) {
                    continue;
                }
                payload[4 + written * 3] = static_cast<uint8_t>(dst & 0xFF);
                payload[4 + written * 3 + 1] =
                    static_cast<uint8_t>((dst >> 8) & 0xFF);
                payload[4 + written * 3 + 2] = cost;
                ++written;
            }
            payload[3] = static_cast<uint8_t>(written);
            n += 2 + written * 3;
        }
        return send(kNodeBroadcast, kMsgHello, payload, n, false, version);
    }

    /* ==================== Приём ==================== */

    // Побайтовый фид (UART-поток): кадры собираются из фрагментов потока.
    // Возвращает число сообщений, доставленных приложению.
    size_t on_bytes(const uint8_t *data, size_t len)
    {
        parser_.feed(data, len);
        size_t delivered = 0;
        Frame f;
        while (parser_.pop(&f)) {
            delivered += process_frame(f);
        }
        stats_.crc_errors = parser_.stats().crc_errors;
        return delivered;
    }

    // Покадровый фид (ESP-NOW/UDP): data — один готовый кадр blimpnet.
    // Возвращает число сообщений, доставленных приложению.
    size_t on_frame(const uint8_t *data, size_t len)
    {
        Frame f;
        if (!decode_frame(data, len, &f)) {
            ++stats_.crc_errors;
            return 0;
        }
        return process_frame(f);
    }

    /* ==================== Время ==================== */

    // Тик монотонного времени: ретрансмиссии need_ack, протухание соседей и
    // неполных сборок, выдача QoS-очереди. now_ms — монотонные миллисекунды
    // (wraparound учтён). Приём использует время последнего tick().
    void tick(uint32_t now_ms)
    {
        now_ms_ = now_ms;
        for (size_t i = 0; i < kMaxPending; ++i) {
            Pending &p = pending_[i];
            if (!p.active || !time_reached(now_ms, p.deadline_ms)) {
                continue;
            }
            if (p.retries_left > 0) {
                --p.retries_left;
                p.deadline_ms = now_ms + cfg_.ack_timeout_ms;
                transmit(p.frame, p.frame_len);
                ++stats_.retransmits;
            } else {
                p.active = false;
                ++stats_.send_failed;
            }
        }
        reassembler_.tick(now_ms);
        for (size_t i = 0; i < kMaxNeighbors; ++i) {
            if (neighbors_[i].active &&
                now_ms - neighbors_[i].entry.last_seen_ms >
                    cfg_.neighbor_timeout_ms) {
                // Потеря соседа: маршруты через него отбрасываются (v1:
                // пересчёт на резервного кандидата или flood-fallback).
                routes_.invalidate_neighbor(neighbors_[i].entry.node_id);
                neighbors_[i].active = false;
            }
        }
        drain_tx_queue();
    }

    /* ==================== Доставка приложению ==================== */

    void set_deliver(DeliverFn fn, void *ctx)
    {
        deliver_fn_ = fn;
        deliver_ctx_ = ctx;
    }

    /* ==================== Состояние/отладка ==================== */

    const NetStats &stats() const { return stats_; }
    const Reassembler::Stats &frag_stats() const { return reassembler_.stats(); }

    // Собственный node id.
    uint16_t node_id() const { return cfg_.node_id; }

    // Таблица маршрутов (v1: обучение из HELLO, выбор next-hop).
    const RouteTable &routes() const { return routes_; }

    // Число активных соседей (из HELLO).
    size_t neighbor_count() const
    {
        size_t n = 0;
        for (size_t i = 0; i < kMaxNeighbors; ++i) {
            if (neighbors_[i].active) {
                ++n;
            }
        }
        return n;
    }

    // Сосед по индексу 0..neighbor_count()-1; false — индекс мимо.
    bool neighbor(size_t index, Neighbor &out) const
    {
        size_t n = 0;
        for (size_t i = 0; i < kMaxNeighbors; ++i) {
            if (!neighbors_[i].active) {
                continue;
            }
            if (n == index) {
                out = neighbors_[i].entry;
                return true;
            }
            ++n;
        }
        return false;
    }

    // Кадры, ожидающие ACK (в т.ч. отложенные повторы).
    size_t pending_count() const
    {
        size_t n = 0;
        for (size_t i = 0; i < kMaxPending; ++i) {
            if (pending_[i].active) {
                ++n;
            }
        }
        return n;
    }

private:
    /* ==================== Приём: обработка кадра ==================== */

    size_t process_frame(const Frame &f)
    {
        ++stats_.rx_frames;

        if (f.src == cfg_.node_id) {
            ++stats_.own_dropped;  // собственный кадр, вернувшийся петлёй
            return 0;
        }
        if (f.ttl == 0) {
            ++stats_.ttl_dropped;
            return 0;
        }

        const bool to_self = (f.dst == cfg_.node_id);
        const bool broadcast = (f.dst == kNodeBroadcast);

        // v1: next-hop дисциплина — чужой unicast ретранслируем, только если
        // кадр адресован нам как next-hop (или flood-маркер 0xFFFF).
        const bool relay_allowed =
            f.version() != kProtoVersion1 ||
            f.next_hop == cfg_.node_id || f.next_hop == kNodeBroadcast;

        // ACK на свой кадр: закрыть повтор, не доставлять и не форвардить.
        if (f.type == kMsgAck && to_self) {
            mark_seen(f.src, f.seq);
            on_ack(f);
            return 0;
        }

        if (seen(f.src, f.seq)) {
            ++stats_.dup_dropped;
            // Дубликат: приложению не доставляем. Но повтор need_ack — это
            // ретрансмиссия: пере-ACK'аем / форвардируем, иначе end-to-end
            // надёжность через дедуп-реле сломается (v1 — только если кадр
            // адресован нам как next-hop).
            if (f.need_ack() && relay_allowed) {
                if (to_self) {
                    send_ack(f);
                } else {
                    forward(f);
                }
            }
            return 0;
        }
        mark_seen(f.src, f.seq);

        if (f.type == kMsgHello) {
            note_hello(f);
        }

        size_t delivered = 0;
        if (to_self || broadcast) {
            if (to_self && f.need_ack()) {
                send_ack(f);
            }
            if (f.type == kMsgHello) {
                // HELLO потребляется роутером (таблица соседей); приложению
                // не доставляется — соседи смотрят через neighbor().
            } else if (f.is_fragment()) {
                FragHeader fh;
                if (!parse_frag_payload(f, &fh)) {
                    ++stats_.frag_dropped;
                    return 0;  // битый фрагмент никому не нужен
                }
                if (reassembler_.push(f, now_ms_)) {
                    deliver(reassembler_.message());
                    ++delivered;
                    ++stats_.frag_reassembled;
                }
            } else {
                Message m;
                m.src = f.src;
                m.dst = f.dst;
                m.type = f.type;
                m.seq = f.seq;
                m.version = f.version();
                m.was_fragmented = false;
                m.data = f.payload;
                m.len = f.len;
                deliver(m);
                ++delivered;
            }
        }
        if (!to_self) {
            if (relay_allowed) {
                forward(f);  // чужой или broadcast — дальше по сети
            } else {
                ++stats_.nh_dropped;  // v1: следующий хоп — не мы
            }
        }
        return delivered;
    }

    void deliver(const Message &m)
    {
        ++stats_.delivered;
        if (deliver_fn_ != nullptr) {
            deliver_fn_(deliver_ctx_, m);
        }
    }

    // Форвардинг кадра дальше: v0 — всем соседям (flood); v1 — своему
    // next-hop (поле кадра пересчитывается по таблице; без маршрута —
    // flood-fallback с маркером 0xFFFF).
    void forward(const Frame &f)
    {
        if (f.ttl <= 1) {
            ++stats_.ttl_dropped;
            return;
        }
        Frame g = f;
        --g.ttl;
        if (g.version() == kProtoVersion1) {
            g.next_hop = route_next_hop(g.dst);
        }
        uint8_t buf[kMaxFrameLen];
        const size_t n = encode_frame(g, buf, sizeof buf);
        if (n > 0) {
            transmit(buf, n);
            ++stats_.forwarded;
        }
    }

    // Выбор next-hop по таблице маршрутов; kNodeBroadcast — flood-fallback.
    uint16_t route_next_hop(uint16_t dst) const
    {
        uint16_t nh = 0;
        uint8_t cost = 0;
        return routes_.next_hop(dst, nh, cost) ? nh : kNodeBroadcast;
    }

    // ACK: направление обратное, seq — эхо seq принятого кадра; ответ идёт
    // в ВЕРСИИ запроса (v0-отправитель не поймёт кадр v1 и наоборот).
    void send_ack(const Frame &f)
    {
        Frame ack;
        ack.src = cfg_.node_id;
        ack.dst = f.src;
        ack.ttl = cfg_.ttl;
        ack.type = kMsgAck;
        ack.seq = f.seq;
        ack.len = 0;
        fill_v1(ack, f.src, f.version());
        uint8_t buf[kMaxFrameLen];
        const size_t n = encode_frame(ack, buf, sizeof buf);
        if (n > 0) {
            transmit(buf, n);
            ++stats_.ack_sent;
        }
    }

    void on_ack(const Frame &f)
    {
        for (size_t i = 0; i < kMaxPending; ++i) {
            Pending &p = pending_[i];
            if (p.active && p.dst == f.src && p.seq == f.seq) {
                p.active = false;
                ++stats_.acked;
                return;
            }
        }
    }

    void note_hello(const Frame &f)
    {
        if (f.len < 2) {
            return;
        }
        NeighborSlot *slot = nullptr;
        for (size_t i = 0; i < kMaxNeighbors; ++i) {
            if (neighbors_[i].active && neighbors_[i].entry.node_id == f.src) {
                slot = &neighbors_[i];
                break;
            }
        }
        if (slot == nullptr) {
            NeighborSlot *oldest = nullptr;
            for (size_t i = 0; i < kMaxNeighbors; ++i) {
                if (!neighbors_[i].active) {
                    slot = &neighbors_[i];
                    break;
                }
                if (oldest == nullptr ||
                    neighbors_[i].entry.last_seen_ms < oldest->entry.last_seen_ms) {
                    oldest = &neighbors_[i];
                }
            }
            if (slot == nullptr) {
                slot = oldest;
            }
            slot->entry = Neighbor{};
        }
        slot->active = true;
        slot->entry.node_id = f.src;
        slot->entry.role = f.payload[0];
        slot->entry.app_ver = f.payload[1];
        slot->entry.hops = (f.ttl <= cfg_.ttl)
                               ? static_cast<uint8_t>(cfg_.ttl - f.ttl)
                               : uint8_t{0};
        slot->entry.last_seen_ms = now_ms_;
        ++slot->entry.hello_count;

        // Маршрутизация v1: прямой сосед + рекламация из HELLO v1
        // (схема: [role][app_ver][ver=1][count][(dst u16 LE, cost)...]).
        // Учимся только из HELLO, полученных НАПРЯМУЮ (ttl == начальному):
        // у пересланного HELLO предыдущий хоп неизвестен (v0-ограничение
        // кадра), маршруты от него были бы с ложным next_hop.
        if (f.ttl == cfg_.ttl) {
            routes_.learn(f.src, f.src, 1);
            if (f.version() == kProtoVersion1 && f.len >= 4 &&
                f.payload[2] == kProtoVersion1) {
                const size_t count = f.payload[3];
                if (4 + count * 3 <= f.len) {
                    for (size_t i = 0; i < count; ++i) {
                        const uint16_t dst = static_cast<uint16_t>(
                            static_cast<uint16_t>(f.payload[4 + i * 3]) |
                            (static_cast<uint16_t>(f.payload[4 + i * 3 + 1])
                             << 8));
                        const uint8_t cost = f.payload[4 + i * 3 + 2];
                        if (dst != cfg_.node_id) {
                            routes_.learn(dst, f.src, cost < RouteTable::kMaxCost
                                                           ? static_cast<uint8_t>(cost + 1)
                                                           : RouteTable::kMaxCost);
                        }
                    }
                }
            }
        }
    }

    /* ==================== Дедупликация (src, seq) ==================== */

    bool seen(uint16_t src, uint16_t seq) const
    {
        for (size_t i = 0; i < kDedupCacheSize; ++i) {
            if (dedup_[i].used && dedup_[i].src == src && dedup_[i].seq == seq) {
                return true;
            }
        }
        return false;
    }

    void mark_seen(uint16_t src, uint16_t seq)
    {
        DedupEntry *slot = nullptr;
        for (size_t i = 0; i < kDedupCacheSize; ++i) {
            if (dedup_[i].used && dedup_[i].src == src && dedup_[i].seq == seq) {
                dedup_[i].stamp = ++dedup_stamp_;
                return;
            }
            if (!dedup_[i].used && slot == nullptr) {
                slot = &dedup_[i];
            }
        }
        if (slot == nullptr) {
            // Кеш полон: вытесняем самый старый (LRU по stamp).
            for (size_t i = 0; i < kDedupCacheSize; ++i) {
                if (slot == nullptr || dedup_[i].stamp < slot->stamp) {
                    slot = &dedup_[i];
                }
            }
        }
        slot->used = true;
        slot->src = src;
        slot->seq = seq;
        slot->stamp = ++dedup_stamp_;
    }

    /* ==================== Повторы (need_ack) ==================== */

    struct Pending {
        bool active = false;
        uint16_t dst = 0;
        uint16_t seq = 0;
        uint8_t retries_left = 0;
        uint32_t deadline_ms = 0;
        uint8_t frame_len = 0;
        uint8_t frame[kMaxFrameLen] = {};
    };

    size_t free_pending() const
    {
        size_t n = 0;
        for (size_t i = 0; i < kMaxPending; ++i) {
            if (!pending_[i].active) {
                ++n;
            }
        }
        return n;
    }

    void start_pending(uint16_t dst, uint16_t seq, const uint8_t *frame, size_t len)
    {
        for (size_t i = 0; i < kMaxPending; ++i) {
            if (pending_[i].active) {
                continue;
            }
            Pending &p = pending_[i];
            p.active = true;
            p.dst = dst;
            p.seq = seq;
            const uint8_t attempts = cfg_.ack_attempts == 0 ? 1 : cfg_.ack_attempts;
            p.retries_left = static_cast<uint8_t>(attempts - 1);
            p.deadline_ms = now_ms_ + cfg_.ack_timeout_ms;
            p.frame_len = static_cast<uint8_t>(len);
            for (size_t k = 0; k < len; ++k) {
                p.frame[k] = frame[k];
            }
            return;
        }
    }

    /* ==================== Прочее ==================== */

    // Версия кадра: явная или из конфигурации (kProtoVersionAuto).
    uint8_t resolved_version(uint8_t version) const
    {
        return version == kProtoVersionAuto ? cfg_.proto_version : version;
    }

    // Дозаполняет v1-поля кадра (версия, класс QoS, next_hop).
    void fill_v1(Frame &f, uint16_t dst, uint8_t version)
    {
        f.set_version(resolved_version(version));
        if (f.version() != kProtoVersion1) {
            return;
        }
        f.set_traffic_class(class_of_type(f.type));
        f.next_hop = dst == kNodeBroadcast ? kNodeBroadcast
                                          : route_next_hop(dst);
    }

    // Отправка кадра: через QoS-очередь (v1 TX-дисциплина) или напрямую.
    // Все дропы очереди (вытеснение и переполнение) — в stats_.qos_dropped.
    void transmit(const uint8_t *buf, size_t len)
    {
        if (!cfg_.use_tx_queue) {
            send_raw(buf, len);
            return;
        }
        const uint32_t dropped_before = tx_queue_.dropped();
        tx_queue_.push(class_of_frame(buf, len), buf, len);
        stats_.qos_dropped += tx_queue_.dropped() - dropped_before;
        drain_tx_queue();
    }

    // Выдача очереди: строгий приоритет классов; при занятости транспорта
    // кадр возвращается в очередь (бэкпрешер) и выдаётся со следующего tick.
    void drain_tx_queue()
    {
        uint8_t buf[kMaxFrameLen];
        size_t n = 0;
        TrafficClass cls = kBulk;
        while (tx_queue_.pop(buf, sizeof buf, n, cls)) {
            if (!send_raw(buf, n)) {
                tx_queue_.restore(cls, buf, n);
                return;
            }
        }
    }

    bool send_raw(const uint8_t *buf, size_t len)
    {
        if (transport_.transmit(buf, len)) {
            ++stats_.tx_frames;
            return true;
        }
        ++stats_.tx_errors;
        return false;
    }

    uint16_t take_seq()
    {
        const uint16_t s = seq_++;
        if (seq_ == kSeqInvalid) {
            seq_ = 0;
        }
        return s;
    }

    // Сравнение таймстампов с учётом wraparound uint32.
    static bool time_reached(uint32_t now_ms, uint32_t deadline_ms)
    {
        return static_cast<int32_t>(now_ms - deadline_ms) >= 0;
    }

    struct DedupEntry {
        bool used = false;
        uint16_t src = 0;
        uint16_t seq = 0;
        uint32_t stamp = 0;
    };

    struct NeighborSlot {
        bool active = false;
        Neighbor entry;
    };

    NetConfig cfg_;
    Transport &transport_;

    Parser parser_;
    Reassembler reassembler_;
    RouteTable routes_;
    TxQueue tx_queue_;

    DedupEntry dedup_[kDedupCacheSize] = {};
    uint32_t dedup_stamp_ = 0;

    Pending pending_[kMaxPending];
    NeighborSlot neighbors_[kMaxNeighbors];
    uint16_t seq_ = 0;
    uint32_t now_ms_ = 0;

    DeliverFn deliver_fn_ = nullptr;
    void *deliver_ctx_ = nullptr;

    NetStats stats_;
};

}  // namespace blimp::net
