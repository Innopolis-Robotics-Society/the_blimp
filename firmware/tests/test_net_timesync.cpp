// Тесты blimpnet v1: time sync — синхронизация времени узлов (модель
// мастер/слейв), конвергенция offset, обработка рассинхрона (outlier'ы,
// stale, step). Спецификация: docs/p2p-network.md (раздел «time sync»).

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

struct Capture {
    static constexpr size_t kMax = 16;
    struct Item {
        uint16_t src = 0;
        uint8_t type = 0;
        size_t len = 0;
        uint8_t data[kMaxMessageLen] = {};
    };
    Item items[kMax];
    size_t count = 0;

    void push(const Message &m)
    {
        if (count >= kMax) {
            return;
        }
        Item &it = items[count++];
        it.src = m.src;
        it.type = m.type;
        it.len = m.len;
        for (size_t i = 0; i < m.len && i < kMaxMessageLen; ++i) {
            it.data[i] = m.data[i];
        }
    }
};

// Узел с NodeApp: service-сообщения потребляются, остальные — в capture.
struct Node {
    MemPort port;
    Router router;
    NodeApp app;
    Capture cap;

    static NetConfig make_cfg(uint16_t id)
    {
        NetConfig cfg;
        cfg.node_id = id;
        return cfg;
    }

    static NodeApp::Config make_app_cfg(uint16_t time_master_id)
    {
        NodeApp::Config cfg;
        cfg.time_master_id = time_master_id;
        cfg.time_sync_period_ms = 1000;
        cfg.hello_period_ms = 100000;  // HELLO не мешает
        return cfg;
    }

    Node(MemMedium &m, uint16_t id, uint16_t time_master_id)
        : port(m), router(make_cfg(id), port),
          app(router, make_app_cfg(time_master_id))
    {
        port.bind(router);
        router.set_deliver(&Node::deliver_fn, this);
    }

    static void deliver_fn(void *ctx, const Message &msg)
    {
        Node *self = static_cast<Node *>(ctx);
        if (!self->app.on_message(msg)) {
            self->cap.push(msg);
        }
    }
};

void pump_all(MemMedium &m)
{
    while (m.pump() > 0) {
    }
}

}  // namespace

TEST(timesync_payload_roundtrip)
{
    uint8_t buf[kTimeSyncRespLen];
    CHECK(make_time_sync_request(buf, sizeof buf, 0x12345678) ==
          kTimeSyncReqLen);
    uint32_t t = 0;
    CHECK(parse_time_sync_request(buf, kTimeSyncReqLen, t));
    CHECK(t == 0x12345678);
    CHECK(!parse_time_sync_request(buf, kTimeSyncReqLen - 1, t));
    CHECK(make_time_sync_request(buf, 3, 1) == 0);

    CHECK(make_time_sync_response(buf, sizeof buf, 1, 2, 3) == kTimeSyncRespLen);
    uint32_t t1 = 0;
    uint32_t t2 = 0;
    uint32_t t3 = 0;
    CHECK(parse_time_sync_response(buf, kTimeSyncRespLen, t1, t2, t3));
    CHECK(t1 == 1);
    CHECK(t2 == 2);
    CHECK(t3 == 3);
    CHECK(!parse_time_sync_response(buf, kTimeSyncRespLen - 1, t1, t2, t3));
}

TEST(timesync_converges_to_master_clock)
{
    // Часы слейва спешат на 500 мс; RTT = 2 мс. После обмена offset ≈ -500.
    TimeSyncClient client;
    uint8_t req[kTimeSyncReqLen];
    const uint32_t t1 = 1500;  // локальное время слейва
    CHECK(client.make_request(req, sizeof req, t1) == kTimeSyncReqLen);

    // Мастер принимает/отвечает по СВОИМ часам (1000), слейв принимает в 1502.
    uint8_t resp[kTimeSyncRespLen];
    CHECK(make_time_sync_response(resp, sizeof resp, t1, 1000, 1000) ==
          kTimeSyncRespLen);
    CHECK(client.on_response(resp, sizeof resp, 1502));
    CHECK(client.is_synced(1502));
    // Сетевое время слейва ≈ время мастера (погрешность ~ RTT/2 = 1 мс).
    CHECK_NEAR(static_cast<double>(client.network_time(1502)), 1000.0, 2.0);

    // Повторный обмен уточняет offset (конвергенция стабильна).
    CHECK(client.make_request(req, sizeof req, 2500) == kTimeSyncReqLen);
    CHECK(make_time_sync_response(resp, sizeof resp, 2500, 2000, 2000) ==
          kTimeSyncRespLen);
    CHECK(client.on_response(resp, sizeof resp, 2502));
    CHECK_NEAR(static_cast<double>(client.network_time(2502)), 2000.0, 2.0);
    CHECK(client.sample_count() == 2);
    CHECK(client.step_count() == 0);  // без скачков — просто конвергенция
}

TEST(timesync_rejects_outliers_and_foreign_replies)
{
    TimeSyncClient client;
    uint8_t req[kTimeSyncReqLen];
    CHECK(client.make_request(req, sizeof req, 1000) == kTimeSyncReqLen);

    // Ответ с чужим t1 (переигрывание/чужой обмен) — отбрасывается.
    uint8_t resp[kTimeSyncRespLen];
    make_time_sync_response(resp, sizeof resp, 999, 500, 500);
    CHECK(!client.on_response(resp, sizeof resp, 1001));
    CHECK(client.reject_count() == 1);

    // Ответ без запроса — отбрасывается.
    TimeSyncClient fresh;
    make_time_sync_response(resp, sizeof resp, 1, 2, 2);
    CHECK(!fresh.on_response(resp, sizeof resp, 3));

    // Outlier: RTT 500 мс > kMaxDelayMs — образец мимо.
    CHECK(client.make_request(req, sizeof req, 2000) == kTimeSyncReqLen);
    make_time_sync_response(resp, sizeof resp, 2000, 1000, 1000);
    CHECK(!client.on_response(resp, sizeof resp, 2500));
    CHECK(client.reject_count() == 2);
    CHECK(!client.is_synced(2500));  // так и не синхронизировались
}

TEST(timesync_stale_and_steps)
{
    TimeSyncClient client;
    uint8_t req[kTimeSyncReqLen];
    uint8_t resp[kTimeSyncRespLen];

    CHECK(client.make_request(req, sizeof req, 1000) == kTimeSyncReqLen);
    make_time_sync_response(resp, sizeof resp, 1000, 1000, 1000);  // offset 0
    CHECK(client.on_response(resp, sizeof resp, 1000));
    CHECK(client.is_synced(1000));
    CHECK(client.is_synced(1000 + TimeSyncClient::kStaleMs));
    // Рассинхрон: свежих образцов давно не было.
    CHECK(!client.is_synced(1000 + TimeSyncClient::kStaleMs + 1));

    // Скачок offset > kStepThresholdMs — step (пересинхронизация «шагом»).
    CHECK(client.make_request(req, sizeof req, 3000) == kTimeSyncReqLen);
    make_time_sync_response(resp, sizeof resp, 3000, 5500, 5500);  // +2500 мс
    CHECK(client.on_response(resp, sizeof resp, 3000));
    CHECK(client.step_count() == 1);
    CHECK(client.offset_ms() == 2500);
    CHECK(client.network_time(3000) == 5500u);
}

TEST(timesync_master_slave_over_network)
{
    // Полный обмен NodeApp: мастер(1) и слейв(2) на общем эфире; часы
    // слейва спешат на 500 мс. После двух обменов сетевое время слейва
    // сходится с временем мастера (погрешность ~ RTT/2).
    MemMedium m;
    Node master(m, 1, 1);  // time_master_id == node id -> мастер
    Node slave(m, 2, 1);   // слейв к мастеру 1

    for (int i = 0; i < 3; ++i) {
        const uint32_t t_master = static_cast<uint32_t>(i) * 1000;
        const uint32_t t_slave = t_master + 500;
        master.router.tick(t_master);
        master.app.tick(t_master);
        slave.router.tick(t_slave);
        slave.app.tick(t_slave);  // отправляет TIME_SYNC_REQ
        pump_all(m);
        pump_all(m);
    }

    CHECK(slave.app.time_sync().sample_count() >= 2);
    CHECK(slave.app.is_time_slave());
    CHECK(master.app.is_time_master());
    CHECK(slave.app.time_sync().is_synced(2500));
    // Сетевое время слейва (локальные 2500) ≈ 2000 по часам мастера.
    CHECK_NEAR(static_cast<double>(slave.app.time_sync().network_time(2500)),
               2000.0, 3.0);
    CHECK(slave.cap.count == 0);  // служебные сообщения приложению не идут
}

int main()
{
    return testfw::run_all();
}
