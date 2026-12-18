// Тесты blimpnet v1: next-hop маршрутизация — таблица маршрутов (distance
// vector из HELLO), выбор next-hop, реакция на потерю соседа (пересчёт на
// резервного кандидата), flood-fallback без маршрута. Спецификация:
// docs/p2p-network.md (раздел «next-hop маршрутизация»).
// Топология-ромб: A(1) — B(2) — C(3) и A(1) — D(4) — C(3).

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

struct Capture {
    static constexpr size_t kMax = 8;
    struct Item {
        uint16_t src = 0;
        uint8_t type = 0;
    };
    Item items[kMax];
    size_t count = 0;

    void push(const Message &m)
    {
        if (count < kMax) {
            items[count].src = m.src;
            items[count].type = m.type;
            ++count;
        }
    }
};

struct Node {
    MemPort port;
    MemFanout fan;
    Router router;
    Capture cap;

    static NetConfig make_cfg(uint16_t id, uint32_t neighbor_timeout_ms)
    {
        NetConfig cfg;
        cfg.node_id = id;
        cfg.proto_version = kProtoVersion1;
        cfg.neighbor_timeout_ms = neighbor_timeout_ms;
        return cfg;
    }

    Node(MemMedium &m, uint16_t id, uint32_t neighbor_timeout_ms)
        : port(m), router(make_cfg(id, neighbor_timeout_ms), fan)
    {
        fan.add(&port);
        port.bind(router);
        router.set_deliver(&Node::deliver_fn, &cap);
    }

    static void deliver_fn(void *ctx, const Message &m)
    {
        static_cast<Capture *>(ctx)->push(m);
    }
};

// Ромб: m_ab = {A, B}, m_bc = {B, C}, m_ad = {A, D}, m_dc = {D, C}.
struct Diamond {
    static constexpr uint32_t kNeighborTimeout = 200;
    MemMedium m_ab;
    MemMedium m_bc;
    MemMedium m_ad;
    MemMedium m_dc;
    Node a;
    Node b;
    Node c;
    Node d;
    MemPort b2;
    MemPort d2;
    MemPort c2;
    MemPort a2;

    Diamond()
        : a(m_ab, 1, kNeighborTimeout), b(m_ab, 2, kNeighborTimeout),
          c(m_bc, 3, kNeighborTimeout), d(m_ad, 4, kNeighborTimeout),
          b2(m_bc), d2(m_dc), c2(m_dc), a2(m_ad)
    {
        b2.bind(b.router);
        b.fan.add(&b2);
        d2.bind(d.router);
        d.fan.add(&d2);
        c2.bind(c.router);
        c.fan.add(&c2);
        a2.bind(a.router);
        a.fan.add(&a2);
    }

    void pump_all()
    {
        for (int i = 0; i < 64; ++i) {
            if (m_ab.pump() + m_bc.pump() + m_ad.pump() + m_dc.pump() == 0) {
                return;
            }
        }
    }

    // Два круга HELLO: сначала узлы учат прямые маршруты, затем рекламация
    // из второго круга строит сквозные (A узнаёт C через B и D).
    void hello_round()
    {
        for (int pass = 0; pass < 2; ++pass) {
            a.router.send_hello(0, 0);
            b.router.send_hello(0, 0);
            c.router.send_hello(0, 0);
            d.router.send_hello(0, 0);
            pump_all();
        }
    }
};

// Цепочка через БАЗУ: x(5) — base(0) — y(3); у базы два интерфейса.
struct Chain {
    MemMedium m1;
    MemMedium m2;
    Node x;
    Node base;
    Node y;
    MemPort base2;

    Chain() : x(m1, 5, 15000), base(m1, 0, 15000), y(m2, 3, 15000), base2(m2)
    {
        base2.bind(base.router);
        base.fan.add(&base2);
    }

    void pump_all()
    {
        for (int i = 0; i < 64; ++i) {
            if (m1.pump() + m2.pump() == 0) {
                return;
            }
        }
    }

    void hello_round()
    {
        for (int pass = 0; pass < 2; ++pass) {
            x.router.send_hello(0, 0);
            base.router.send_hello(0, 0);
            y.router.send_hello(0, 0);
            pump_all();
        }
    }
};

}  // namespace

TEST(route_table_learn_and_select)
{
    RouteTable t;
    uint16_t nh = 0;
    uint8_t cost = 0;
    CHECK(!t.next_hop(3, nh, cost));  // пусто

    // Прямой сосед и маршрут через него.
    CHECK(t.learn(2, 2, 1));
    CHECK(t.learn(3, 2, 2));
    CHECK(t.next_hop(3, nh, cost));
    CHECK(nh == 2);
    CHECK(cost == 2);
    CHECK(t.count() == 2);

    // Второй кандидат (та же стоимость): выбор детерминирован (меньший id).
    CHECK(t.learn(3, 4, 2));
    CHECK(t.next_hop(3, nh, cost));
    CHECK(nh == 2);

    // Ухудшение маршрута через того же next_hop — стоимость обновляется,
    // лучшим становится кандидат с меньшей стоимостью.
    CHECK(t.learn(3, 2, 3));
    CHECK(t.next_hop(3, nh, cost));
    CHECK(nh == 4);
    CHECK(cost == 2);

    // Потеря соседа 4: остаётся кандидат через 2 (пересчёт).
    t.invalidate_neighbor(4);
    CHECK(t.next_hop(3, nh, cost));
    CHECK(nh == 2);
    CHECK(cost == 3);

    // Потеря соседа 2: маршрута нет -> flood-fallback на вызывающей стороне.
    t.invalidate_neighbor(2);
    CHECK(!t.next_hop(3, nh, cost));
    CHECK(t.count() == 0);

    // «Яд» (cost == kMaxCost): маршрут через via отбрасывается.
    CHECK(t.learn(5, 2, 1));
    CHECK(t.learn(5, 2, RouteTable::kMaxCost));
    CHECK(!t.next_hop(5, nh, cost));

    // Некорректные аргументы: только broadcast-адреса и нулевая стоимость
    // (0x0000 — ЛЕГАЛЬНЫЙ адрес базы, см. route_base_node_id).
    CHECK(!t.learn(kNodeBroadcast, 2, 1));
    CHECK(!t.learn(3, kNodeBroadcast, 1));
    CHECK(!t.learn(3, 2, 0));
}

TEST(route_base_node_id_and_slot_reuse)
{
    // 0x0000 (kNodeBase, база/земля) — легальный node id: маршруты к базе
    // и через базу учатся как любые другие (MAJOR-1 ревью).
    RouteTable t;
    uint16_t nh = 0;
    uint8_t cost = 0;
    CHECK(t.learn(0, 0, 1));   // прямой сосед — база
    CHECK(t.learn(3, 0, 2));   // к 3 через базу (next_hop = 0x0000)
    CHECK(t.next_hop(0, nh, cost));
    CHECK(nh == 0);
    CHECK(cost == 1);
    CHECK(t.next_hop(3, nh, cost));
    CHECK(nh == 0);
    CHECK(cost == 2);

    // Слоты таблицы переиспользуются после потери соседа (как C++ alloc).
    RouteTable full;
    for (uint16_t i = 1; i <= RouteTable::kMaxRoutes; ++i) {
        CHECK(full.learn(i, i, 1));
    }
    CHECK(!full.learn(100, 100, 1));  // таблица полна
    full.invalidate_neighbor(5);
    CHECK(full.learn(100, 100, 1));   // освободившийся слот переиспользован
}

TEST(route_chain_a_b_c_uses_next_hop)
{
    Diamond net;
    net.hello_round();

    // A знает маршрут к C через B (A->B->C, cost 2).
    uint16_t nh = 0;
    uint8_t cost = 0;
    CHECK(net.a.router.routes().next_hop(3, nh, cost));
    CHECK(nh == 2);
    CHECK(cost == 2);

    const uint32_t b_fwd = net.b.router.stats().forwarded;
    const uint32_t d_nh = net.d.router.stats().nh_dropped;
    CHECK(net.a.router.send(3, kMsgTelemetry, nullptr, 0) != kSeqInvalid);
    net.pump_all();

    CHECK(net.c.cap.count == 1);            // доставлено
    CHECK(net.b.router.stats().forwarded == b_fwd + 1);  // реле — B
    CHECK(net.d.router.stats().nh_dropped == d_nh + 1);  // D не тронут (чужой next_hop)
}

TEST(route_neighbor_loss_recomputes)
{
    Diamond net;
    net.hello_round();

    // До потери: A выбирает B (tie-break по меньшему id) — D резерв.
    uint16_t nh = 0;
    uint8_t cost = 0;
    CHECK(net.a.router.routes().next_hop(3, nh, cost));
    CHECK(nh == 2);
    const uint32_t b_fwd = net.b.router.stats().forwarded;
    const uint32_t d_nh = net.d.router.stats().nh_dropped;

    CHECK(net.a.router.send(3, kMsgTelemetry, nullptr, 0) != kSeqInvalid);
    net.pump_all();
    CHECK(net.c.cap.count == 1);
    CHECK(net.b.router.stats().forwarded == b_fwd + 1);  // через B
    CHECK(net.d.router.stats().nh_dropped == d_nh + 1);  // D не реле (чужой next_hop)

    // B молчит (пропал), D жив — обновляет A своё присутствие HELLO'ом.
    net.a.router.tick(1000);   // выставить время ДО доставки HELLO от D
    net.d.router.send_hello(0, 0);
    net.pump_all();
    net.a.router.tick(1200);   // сосед B (виден в 0) протух -> маршруты через B отброшены

    CHECK(!net.a.router.routes().next_hop(2, nh, cost));  // B потерян
    CHECK(net.a.router.routes().next_hop(3, nh, cost));   // пересчёт на D
    CHECK(nh == 4);

    // Счётчики реле — строго вокруг второй отправки (HELLO-реле выше
    // не считаются).
    const uint32_t b_fwd2 = net.b.router.stats().forwarded;
    const uint32_t d_fwd2 = net.d.router.stats().forwarded;
    CHECK(net.a.router.send(3, kMsgTelemetry, nullptr, 0) != kSeqInvalid);
    net.pump_all();
    CHECK(net.c.cap.count == 2);             // доставлено и после потери B
    CHECK(net.b.router.stats().forwarded == b_fwd2);      // B больше не реле
    CHECK(net.d.router.stats().forwarded == d_fwd2 + 1);  // реле — D
}

TEST(route_flood_fallback_without_routes)
{
    Diamond net;
    // Без HELLO маршрутов нет: unicast v1 идёт flood-маркером, реле — все.
    CHECK(net.a.router.send(3, kMsgCommand, nullptr, 0) != kSeqInvalid);
    net.pump_all();
    CHECK(net.c.cap.count == 1);
    CHECK(net.b.router.stats().forwarded >= 1);
    CHECK(net.d.router.stats().forwarded >= 1);
}

TEST(route_to_and_through_base)
{
    // База (0x0000) — полноценный участник next-hop маршрутизации:
    // маршрут К базе (next_hop = 0x0000) и ЧЕРЕЗ базу (база — реле).
    Chain net;
    net.hello_round();

    uint16_t nh = 0;
    uint8_t cost = 0;
    // К базе: x(5) -> base(0) напрямую.
    CHECK(net.x.router.routes().next_hop(0, nh, cost));
    CHECK(nh == 0);
    CHECK(cost == 1);
    // Через базу: x(5) -> y(3) next_hop = 0x0000 (база-реле).
    CHECK(net.x.router.routes().next_hop(3, nh, cost));
    CHECK(nh == 0);
    CHECK(cost == 2);

    // Доставка К базе по маршруту (next_hop = 0x0000).
    CHECK(net.x.router.send(0, kMsgTelemetry, nullptr, 0) != kSeqInvalid);
    net.pump_all();
    CHECK(net.base.cap.count == 1);
    CHECK(net.base.cap.items[0].src == 5);

    // Доставка ЧЕРЕЗ базу: база форвардит кадр с чужим dst.
    const uint32_t base_fwd = net.base.router.stats().forwarded;
    CHECK(net.x.router.send(3, kMsgCommand, nullptr, 0) != kSeqInvalid);
    net.pump_all();
    CHECK(net.y.cap.count == 1);
    CHECK(net.y.cap.items[0].src == 5);
    CHECK(net.base.router.stats().forwarded == base_fwd + 1);  // реле — база
}

int main()
{
    return testfw::run_all();
}
