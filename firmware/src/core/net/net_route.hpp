#pragma once

// blimpnet: таблица маршрутов и выбор next-hop (v1). Спецификация:
// docs/p2p-network.md (раздел «next-hop маршрутизация»).
//
// Модель: distance-vector поверх HELLO. Каждый узел рекламирует в v1-HELLO
// свои маршруты (dst, cost); сосед учит маршрут к dst через рекламодателя с
// стоимостью cost+1. Прямой сосед — маршрут cost=1 (next_hop = сам сосед).
// На dst хранится до kCandidates кандидатов (лучший + резерв): потеря
// соседа отбрасывает все маршруты через него и выбор пересчитывается на
// резервный кандидат (или flood-fallback, если кандидатов нет).
//
// Петли DV ограничиваются TTL кадра и kMaxCost (маршруты с cost > kMaxCost
// считаются недостижимыми и выбрасываются — «яд»). flood+TTL остаётся
// fallback: без маршрута кадр идёт с next_hop = kNodeBroadcast и
// ретранслируется как в v0.
//
// Чистое ядро: без HAL/динамики, фиксированные таблицы.

#include "core/net/net_types.hpp"

namespace blimp::net {

// Кандидат маршрута: через кого и сколько хопов до dst.
struct RouteCandidate {
    uint16_t next_hop = 0;
    uint8_t cost = 0;
    bool used = false;
};

class RouteTable {
public:
    static constexpr size_t kMaxRoutes = 16;   // маршрутов (dst)
    static constexpr size_t kCandidates = 2;   // кандидатов на маршрут
    static constexpr uint8_t kMaxCost = 15;    // дальше — «недостижимо»

    // Учит маршрут: dst достижим через via за cost хопов (cost=1, dst==via —
    // прямой сосед). 0x0000 (kNodeBase, база/земля) — ЛЕГАЛЬНЫЙ адрес:
    // маршруты к базе и через базу учатся как любые другие.
    // cost == kMaxCost — «яд»: маршрут через via отбрасывается.
    // false — аргументы мимо (broadcast-адреса, cost == 0) / таблица полна
    // и новый маршрут хуже всех.
    bool learn(uint16_t dst, uint16_t via, uint8_t cost)
    {
        if (dst == kNodeBroadcast || via == kNodeBroadcast || cost == 0) {
            return false;
        }
        if (cost >= kMaxCost) {
            invalidate_pair(dst, via);  // яд: маршрут через via недостижим
            return true;
        }
        RouteEntry *e = find(dst);
        if (e == nullptr) {
            e = alloc(dst);
            if (e == nullptr) {
                return false;
            }
        }
        // Тот же next_hop — обновляем стоимость (с соседом договорились).
        for (size_t i = 0; i < kCandidates; ++i) {
            RouteCandidate &c = e->cand[i];
            if (c.used && c.next_hop == via) {
                c.cost = cost;
                return true;
            }
        }
        for (size_t i = 0; i < kCandidates; ++i) {
            RouteCandidate &c = e->cand[i];
            if (!c.used) {
                c.used = true;
                c.next_hop = via;
                c.cost = cost;
                return true;
            }
        }
        // Мест нет: заменяем худшего кандидата, если новый лучше.
        RouteCandidate *worst = &e->cand[0];
        if (e->cand[1].cost > worst->cost) {
            worst = &e->cand[1];
        }
        if (cost >= worst->cost) {
            return false;
        }
        worst->next_hop = via;
        worst->cost = cost;
        return true;
    }

    // Лучший маршрут к dst: минимальная стоимость, при равенстве — меньший
    // node id next_hop (детерминизм). false — маршрута нет (flood-fallback).
    bool next_hop(uint16_t dst, uint16_t &out, uint8_t &cost) const
    {
        const RouteEntry *e = find(dst);
        if (e == nullptr) {
            return false;
        }
        const RouteCandidate *best = nullptr;
        for (size_t i = 0; i < kCandidates; ++i) {
            const RouteCandidate &c = e->cand[i];
            if (!c.used) {
                continue;
            }
            if (best == nullptr || c.cost < best->cost ||
                (c.cost == best->cost && c.next_hop < best->next_hop)) {
                best = &c;
            }
        }
        if (best == nullptr) {
            return false;
        }
        out = best->next_hop;
        cost = best->cost;
        return true;
    }

    // Потеря соседа: все маршруты через него отбрасываются (пересчёт на
    // резервного кандидата или flood-fallback).
    void invalidate_neighbor(uint16_t neighbor)
    {
        for (size_t i = 0; i < kMaxRoutes; ++i) {
            RouteEntry &e = entries_[i];
            if (!e.used) {
                continue;
            }
            for (size_t k = 0; k < kCandidates; ++k) {
                if (e.cand[k].used && e.cand[k].next_hop == neighbor) {
                    e.cand[k] = RouteCandidate{};
                }
            }
            if (!e.cand[0].used && !e.cand[1].used) {
                e = RouteEntry{};
            }
        }
    }

    // Обход таблицы (HELLO-реклама, отладка): маршрут index 0..count()-1.
    // Среди кандидатов возвращается лучший (next_hop()).
    bool route(size_t index, uint16_t &dst, uint16_t &nh, uint8_t &cost) const
    {
        size_t n = 0;
        for (size_t i = 0; i < kMaxRoutes; ++i) {
            if (!entries_[i].used) {
                continue;
            }
            if (n == index) {
                dst = entries_[i].dst;
                return next_hop(dst, nh, cost);
            }
            ++n;
        }
        return false;
    }

    size_t count() const
    {
        size_t n = 0;
        for (size_t i = 0; i < kMaxRoutes; ++i) {
            if (entries_[i].used) {
                ++n;
            }
        }
        return n;
    }

    void clear() { *this = RouteTable{}; }

private:
    struct RouteEntry {
        uint16_t dst = 0;
        bool used = false;
        RouteCandidate cand[kCandidates];
    };

    RouteEntry *find(uint16_t dst)
    {
        for (size_t i = 0; i < kMaxRoutes; ++i) {
            if (entries_[i].used && entries_[i].dst == dst) {
                return &entries_[i];
            }
        }
        return nullptr;
    }

    const RouteEntry *find(uint16_t dst) const
    {
        for (size_t i = 0; i < kMaxRoutes; ++i) {
            if (entries_[i].used && entries_[i].dst == dst) {
                return &entries_[i];
            }
        }
        return nullptr;
    }

    RouteEntry *alloc(uint16_t dst)
    {
        for (size_t i = 0; i < kMaxRoutes; ++i) {
            if (!entries_[i].used) {
                entries_[i] = RouteEntry{};
                entries_[i].used = true;
                entries_[i].dst = dst;
                return &entries_[i];
            }
        }
        return nullptr;
    }

    void invalidate_pair(uint16_t dst, uint16_t via)
    {
        RouteEntry *e = find(dst);
        if (e == nullptr) {
            return;
        }
        for (size_t i = 0; i < kCandidates; ++i) {
            if (e->cand[i].used && e->cand[i].next_hop == via) {
                e->cand[i] = RouteCandidate{};
            }
        }
        if (!e->cand[0].used && !e->cand[1].used) {
            *e = RouteEntry{};
        }
    }

    RouteEntry entries_[kMaxRoutes];
};

}  // namespace blimp::net
