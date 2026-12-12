#pragma once

// blimpnet — лёгкий P2P-протокол бортовой сети: типы и константы кадра.
// Спецификация: docs/p2p-network.md.
//
// Чистое ядро: без HAL/POSIX/stdio, без динамической памяти. Сериализация —
// little-endian явными байтовыми операциями (без структурного паддинга).
// Код header-only (inline): один и тот же код идёт в прошивку FC, в ESP и в
// хостовые тесты без правок списков сборки.

#include <cstddef>
#include <cstdint>

namespace blimp::net {

/* ==================== Константы кадра ==================== */

constexpr uint8_t kSyncByte = 0xAA;

// Полезная нагрузка кадра: 0..240 байт (ESP-NOW несёт <= 250 Б за пакет).
constexpr size_t kMaxPayload = 240;

constexpr size_t kHeaderLen = 11;                                      // v0: sync..len
constexpr size_t kHeaderLenV1 = 13;                                    // v1: + next_hop
constexpr size_t kCrcLen = 2;                                          // crc16, LE
// Буферный потолок: самый длинный кадр — v1 (255 Б). Кадр v0 — до 253 Б
// (kHeaderLen + kMaxPayload + kCrcLen); на проводе длина v0 не изменилась.
constexpr size_t kMaxFrameLen = kHeaderLenV1 + kMaxPayload + kCrcLen;   // 255

// Смещения полей заголовка v0 (все многобайтовые поля — little-endian).
constexpr size_t kOffSync = 0;
constexpr size_t kOffVerFlags = 1;
constexpr size_t kOffSrc = 2;
constexpr size_t kOffDst = 4;
constexpr size_t kOffTtl = 6;
constexpr size_t kOffType = 7;
constexpr size_t kOffSeq = 8;
constexpr size_t kOffLen = 10;

// Смещения заголовка v1 (после dst добавлено next_hop, поля сдвинуты на +2).
constexpr size_t kOffNextHopV1 = 6;
constexpr size_t kOffTtlV1 = 8;
constexpr size_t kOffTypeV1 = 9;
constexpr size_t kOffSeqV1 = 10;
constexpr size_t kOffLenV1 = 12;

// Версии протокола (поле ver/flags).
constexpr uint8_t kProtoVersion0 = 0;
constexpr uint8_t kProtoVersion1 = 1;
// Сентинел для Router::send: версия из NetConfig::proto_version.
constexpr uint8_t kProtoVersionAuto = 0xFF;

// ver/flags: [7..6] версия, [5] need_ack, [4] fragment,
// v1: [3..2] класс QoS (TrafficClass), [1..0] резерв (v0: [3..0] резерв).
constexpr uint8_t kVersionShift = 6;
constexpr uint8_t kVersionMask = 0xC0;
constexpr uint8_t kFlagNeedAck = 0x20;
constexpr uint8_t kFlagFragment = 0x10;
constexpr uint8_t kFlagClassShift = 2;
constexpr uint8_t kClassMask = 0x0C;
constexpr uint8_t kFlagReservedMask = 0x03;

// Адресация.
constexpr uint16_t kNodeBase = 0x0000;       // база/земля
constexpr uint16_t kNodeBroadcast = 0xFFFF;  // всем

// Значение seq, возвращаемое send()/send_long() при отказе.
constexpr uint16_t kSeqInvalid = 0xFFFF;

/* ==================== Типы сообщений ==================== */

enum MsgType : uint8_t {
    kMsgHello = 0x01,       // discovery: «я тут, моя роль/версия»
    kMsgPing = 0x02,        // проверка связи
    kMsgPong = 0x03,
    kMsgAck = 0x04,         // подтверждение (эхо seq принятого кадра)
    kMsgChannelSwitch = 0x05,  // координация канала транспорта (см. net_node.hpp)
    kMsgRpcRequest = 0x06,     // удалённая консоль: запрос команды (net_node.hpp)
    kMsgRpcResponse = 0x07,    // удалённая консоль: ответ команды
    kMsgTimeSyncReq = 0x08,    // синхронизация времени: запрос (net_timesync.hpp, v1)
    kMsgTimeSyncResp = 0x09,   // синхронизация времени: ответ (net_timesync.hpp, v1)
    kMsgTelemetry = 0x10,   // потоковая телеметрия (best-effort)
    kMsgCommand = 0x11,     // команды (need_ack)
    kMsgMission = 0x12,     // части миссии (фрагментация, need_ack)
    kMsgLog = 0x20,         // события/логи (best-effort)
    kMsgFileStart = 0x30,   // перенос файлов (need_ack на чанки)
    kMsgFileChunk = 0x31,
    kMsgFileEnd = 0x32,
    kMsgEcho = 0x7E,        // отладка
    kMsgReserved = 0x7F,
};

/* ==================== Классы трафика (QoS, v1) ==================== */

// Классы трафика blimpnet (порядок = приоритет: 3 — самый срочный).
// На проводе v1: биты [3..2] ver/flags. На v0-кадрах класс выводится из типа
// (class_of_type) — одна и та же классификация на всех хопах.
enum TrafficClass : uint8_t {
    kBulk = 0,       // OTA/файлы/логи/миссии — дропаются первыми
    kTelemetry = 1,  // телеметрия, PING/PONG, HELLO
    kCommand = 2,    // RC/команды, RPC, CHANNEL_SWITCH, TIME_SYNC_*
    kCritical = 3,   // ACK и критичное служебное
};

// Класс трафика по типу сообщения (см. docs/p2p-network.md, QoS v1).
constexpr TrafficClass class_of_type(uint8_t type)
{
    switch (type) {
        case kMsgAck:
            return kCritical;
        case kMsgCommand:
        case kMsgRpcRequest:
        case kMsgRpcResponse:
        case kMsgChannelSwitch:
        case kMsgTimeSyncReq:
        case kMsgTimeSyncResp:
            return kCommand;
        case kMsgTelemetry:
        case kMsgPing:
        case kMsgPong:
        case kMsgHello:
        case kMsgEcho:
            return kTelemetry;
        default:
            return kBulk;  // FILE_*, MISSION, LOG, резерв
    }
}

/* ==================== Кадр ==================== */

// Кадр blimpnet: поля 1:1 как на проводе (см. docs/p2p-network.md).
struct Frame {
    uint8_t ver_flags = 0;
    uint16_t src = 0;
    uint16_t dst = 0;
    // v1: ближайший хоп (kNodeBroadcast — flood/fallback); в v0 не на проводе.
    uint16_t next_hop = kNodeBroadcast;
    uint8_t ttl = 0;
    uint8_t type = 0;
    uint16_t seq = 0;
    uint8_t len = 0;
    uint8_t payload[kMaxPayload] = {};

    uint8_t version() const
    {
        return static_cast<uint8_t>((ver_flags & kVersionMask) >> kVersionShift);
    }

    void set_version(uint8_t ver)
    {
        ver_flags = static_cast<uint8_t>(
            (ver_flags & static_cast<uint8_t>(~kVersionMask)) |
            ((static_cast<uint8_t>(ver) << kVersionShift) & kVersionMask));
    }

    bool need_ack() const { return (ver_flags & kFlagNeedAck) != 0; }

    void set_need_ack(bool on)
    {
        ver_flags = on ? static_cast<uint8_t>(ver_flags | kFlagNeedAck)
                       : static_cast<uint8_t>(ver_flags & static_cast<uint8_t>(~kFlagNeedAck));
    }

    bool is_fragment() const { return (ver_flags & kFlagFragment) != 0; }

    void set_fragment(bool on)
    {
        ver_flags = on ? static_cast<uint8_t>(ver_flags | kFlagFragment)
                       : static_cast<uint8_t>(ver_flags & static_cast<uint8_t>(~kFlagFragment));
    }

    // Класс QoS (только v1-кадры: биты [3..2]; у v0 класс — из типа).
    TrafficClass traffic_class() const
    {
        return version() == kProtoVersion1
                   ? static_cast<TrafficClass>(
                         (ver_flags & kClassMask) >> kFlagClassShift)
                   : class_of_type(type);
    }

    void set_traffic_class(TrafficClass cls)
    {
        ver_flags = static_cast<uint8_t>(
            (ver_flags & static_cast<uint8_t>(~kClassMask)) |
            ((static_cast<uint8_t>(cls) << kFlagClassShift) & kClassMask));
    }
};

/* ==================== Прикладной слой ==================== */

// Сообщение, доставляемое приложению (напрямую или собранное из фрагментов).
// data указывает на внутренний буфер: валиден только во время вызова
// обработчика доставки (см. Router::set_deliver).
struct Message {
    uint16_t src = 0;
    uint16_t dst = 0;
    uint8_t type = 0;
    uint16_t seq = 0;             // seq кадра (для собранного — завершившего сборку)
    uint8_t version = kProtoVersion0;  // версия протокола кадра (v0/v1)
    bool was_fragmented = false;
    const uint8_t *data = nullptr;
    size_t len = 0;
};

// Сосед из HELLO (таблица для статуса/отладки).
struct Neighbor {
    uint16_t node_id = 0;
    uint8_t role = 0;
    uint8_t app_ver = 0;
    uint8_t hops = 0;            // ttl-подсказка: 0 — прямой сосед
    uint32_t last_seen_ms = 0;
    uint32_t hello_count = 0;
};

// Счётчики роутера (телеметрия/отладка/тесты).
struct NetStats {
    uint32_t rx_frames = 0;      // валидных кадров принято
    uint32_t tx_frames = 0;      // передано в транспорт (исходящие + форвард + повторы)
    uint32_t tx_errors = 0;      // транспорт отклонил кадр
    uint32_t delivered = 0;      // доставлено приложению (сообщений)
    uint32_t forwarded = 0;      // форвардингов
    uint32_t dup_dropped = 0;    // дубликатов (src,seq) отсечено
    uint32_t ttl_dropped = 0;    // отсечено по TTL
    uint32_t own_dropped = 0;    // собственные кадры, вернувшиеся петлёй
    uint32_t crc_errors = 0;     // отброшено по CRC (потоковый путь)
    uint32_t retransmits = 0;    // повторов need_ack-кадров
    uint32_t acked = 0;          // получено ACK на свои кадры
    uint32_t ack_sent = 0;       // отправлено ACK
    uint32_t send_failed = 0;    // отказы send()/send_long() (нет места/исчерпание)
    uint32_t frag_sent = 0;      // отправлено фрагментов
    uint32_t frag_reassembled = 0;  // собрано сообщений из фрагментов
    uint32_t frag_dropped = 0;   // отсечено битых/протухших фрагментов
    uint32_t nh_dropped = 0;     // v1: кадр не для нас как next-hop (не реле)
    uint32_t qos_dropped = 0;    // QoS-очередь: отброшено при перегрузке
};

}  // namespace blimp::net
