// Тесты blimpnet v1: QoS — классы трафика, приоритетная TX-очередь,
// поведение при перегрузке (первым дропается Bulk). Спецификация:
// docs/p2p-network.md (раздел «QoS/приоритеты»).

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

// Транспорт-запись: принимает кадры, пока не «занят»; запоминает порядок.
struct LogTransport : Transport {
    static constexpr size_t kMax = 16;
    uint8_t types[kMax];
    size_t count = 0;
    bool busy = false;

    bool transmit(const uint8_t *frame, size_t len) override
    {
        if (busy || count >= kMax || frame == nullptr || len < kHeaderLen) {
            return false;
        }
        types[count++] = frame[kOffType];
        return true;
    }
};

size_t push_frame(TxQueue &q, TrafficClass cls, uint8_t marker)
{
    uint8_t buf[kMaxFrameLen];
    buf[0] = marker;
    for (size_t i = 1; i < 16; ++i) {
        buf[i] = marker;
    }
    return q.push(cls, buf, 16) ? 1 : 0;
}

}  // namespace

TEST(qos_class_of_type)
{
    CHECK(class_of_type(kMsgAck) == kCritical);
    CHECK(class_of_type(kMsgCommand) == kCommand);
    CHECK(class_of_type(kMsgRpcRequest) == kCommand);
    CHECK(class_of_type(kMsgChannelSwitch) == kCommand);
    CHECK(class_of_type(kMsgTimeSyncReq) == kCommand);
    CHECK(class_of_type(kMsgTelemetry) == kTelemetry);
    CHECK(class_of_type(kMsgPing) == kTelemetry);
    CHECK(class_of_type(kMsgHello) == kTelemetry);
    CHECK(class_of_type(kMsgFileChunk) == kBulk);
    CHECK(class_of_type(kMsgFileStart) == kBulk);
    CHECK(class_of_type(kMsgLog) == kBulk);
    CHECK(class_of_type(kMsgMission) == kBulk);
}

TEST(qos_priority_order)
{
    // Строгий приоритет: Critical > Command > Telemetry > Bulk; FIFO внутри.
    TxQueue q;
    CHECK(q.push(kBulk, reinterpret_cast<const uint8_t *>("b1"), 2));
    CHECK(q.push(kTelemetry, reinterpret_cast<const uint8_t *>("t1"), 2));
    CHECK(q.push(kCommand, reinterpret_cast<const uint8_t *>("c1"), 2));
    CHECK(q.push(kBulk, reinterpret_cast<const uint8_t *>("b2"), 2));
    CHECK(q.push(kCritical, reinterpret_cast<const uint8_t *>("k1"), 2));
    CHECK(q.push(kCommand, reinterpret_cast<const uint8_t *>("c2"), 2));
    CHECK(q.size() == 6);

    uint8_t buf[16];
    size_t len = 0;
    TrafficClass cls = kBulk;
    CHECK(q.pop(buf, sizeof buf, len, cls));
    CHECK(cls == kCritical);
    CHECK(buf[0] == 'k');
    CHECK(q.pop(buf, sizeof buf, len, cls));
    CHECK(cls == kCommand);
    CHECK(buf[0] == 'c' && buf[1] == '1');  // FIFO внутри класса
    CHECK(q.pop(buf, sizeof buf, len, cls));
    CHECK(buf[0] == 'c' && buf[1] == '2');
    CHECK(q.pop(buf, sizeof buf, len, cls));
    CHECK(cls == kTelemetry);
    CHECK(q.pop(buf, sizeof buf, len, cls));
    CHECK(cls == kBulk);
    CHECK(buf[0] == 'b' && buf[1] == '1');
    CHECK(q.pop(buf, sizeof buf, len, cls));
    CHECK(buf[0] == 'b' && buf[1] == '2');
    CHECK(!q.pop(buf, sizeof buf, len, cls));
}

TEST(qos_overload_drops_bulk_first)
{
    // Перегрузка (пул kCapacity = 8): входящий Critical вытесняет Bulk.
    TxQueue q;
    CHECK(push_frame(q, kBulk, 1));
    CHECK(push_frame(q, kBulk, 2));
    CHECK(push_frame(q, kTelemetry, 3));
    CHECK(push_frame(q, kTelemetry, 4));
    CHECK(push_frame(q, kCommand, 5));
    CHECK(push_frame(q, kCommand, 6));
    CHECK(push_frame(q, kCritical, 7));
    CHECK(push_frame(q, kCritical, 8));
    CHECK(q.size() == TxQueue::kCapacity);  // пул полон

    // Critical при полном пуле: вытесняется самый старый Bulk.
    CHECK(q.push(kCritical, reinterpret_cast<const uint8_t *>("k9"), 2));
    CHECK(q.dropped() == 1);
    CHECK(q.dropped(kBulk) == 1);
    CHECK(q.size(kBulk) == 1);
    CHECK(q.size(kCritical) == 3);

    // Bulk при полном пуле: ниже Bulk ничего нет — дропается входящий.
    CHECK(!q.push(kBulk, reinterpret_cast<const uint8_t *>("ba"), 2));
    CHECK(q.dropped() == 2);
    CHECK(q.dropped(kBulk) == 2);
    CHECK(q.size(kBulk) == 1);

    // Telemetry вытесняет оставшийся Bulk (самый низкий класс).
    CHECK(q.push(kTelemetry, reinterpret_cast<const uint8_t *>("t9"), 2));
    CHECK(q.dropped(kBulk) == 3);
    CHECK(q.size(kBulk) == 0);
    CHECK(q.size(kTelemetry) == 3);
}

TEST(qos_restore_keeps_order)
{
    // Бэкпрешер: pop с возвратом (restore) не теряет кадр и не меняет порядок.
    TxQueue q;
    CHECK(q.push(kCommand, reinterpret_cast<const uint8_t *>("c1"), 2));
    CHECK(q.push(kCommand, reinterpret_cast<const uint8_t *>("c2"), 2));
    uint8_t buf[16];
    size_t len = 0;
    TrafficClass cls = kBulk;
    CHECK(q.pop(buf, sizeof buf, len, cls));
    CHECK(buf[0] == 'c' && buf[1] == '1');
    CHECK(q.restore(cls, buf, len));
    CHECK(q.size(kCommand) == 2);
    CHECK(q.pop(buf, sizeof buf, len, cls));
    CHECK(buf[0] == 'c' && buf[1] == '1');  // порядок сохранён
    CHECK(q.pop(buf, sizeof buf, len, cls));
    CHECK(buf[0] == 'c' && buf[1] == '2');
}

TEST(router_tx_queue_sends_priority_first)
{
    // Ростовой сценарий: транспорт занят — кадры копятся в очереди; при
    // освобождении уходят в порядке классов (Command раньше Bulk).
    LogTransport log;
    NetConfig cfg;
    cfg.node_id = 1;
    cfg.use_tx_queue = true;
    Router router(cfg, log);

    log.busy = true;
    CHECK(router.send(2, kMsgFileChunk, nullptr, 0) != kSeqInvalid);   // Bulk
    CHECK(router.send(2, kMsgTelemetry, nullptr, 0) != kSeqInvalid);   // Telemetry
    CHECK(router.send(2, kMsgCommand, nullptr, 0) != kSeqInvalid);     // Command
    CHECK(log.count == 0);  // транспорт занят — всё в очереди

    log.busy = false;
    router.tick(1000);  // бэкпрешер прошёл — очередь выдаётся по приоритету
    CHECK(log.count == 3);
    CHECK(log.types[0] == kMsgCommand);
    CHECK(log.types[1] == kMsgTelemetry);
    CHECK(log.types[2] == kMsgFileChunk);
    CHECK(router.stats().qos_dropped == 0);
}

TEST(router_tx_queue_drops_bulk_on_overload)
{
    // Перегрузка очереди роутера: Bulk дропается первым, Command проходит.
    LogTransport log;
    NetConfig cfg;
    cfg.node_id = 1;
    cfg.use_tx_queue = true;
    Router router(cfg, log);

    log.busy = true;
    // Забиваем пул кадрами Bulk (kCapacity = 8) и уходим в переполнение.
    for (int i = 0; i < 8; ++i) {
        CHECK(router.send(2, kMsgFileChunk, nullptr, 0) != kSeqInvalid);
    }
    router.send(2, kMsgLog, nullptr, 0);  // 9-й Bulk — в очередь не влез
    CHECK(router.stats().qos_dropped == 1);
    router.send(2, kMsgCommand, nullptr, 0);  // Command вытесняет Bulk
    CHECK(router.stats().qos_dropped == 2);
    CHECK(log.count == 0);

    log.busy = false;
    router.tick(1000);
    CHECK(log.count == 8);  // 1 Command + 7 Bulk
    CHECK(log.types[0] == kMsgCommand);  // приоритет — первым
}

int main()
{
    return testfw::run_all();
}
