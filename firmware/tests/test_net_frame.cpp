// Тесты blimpnet: кадр, CRC, кодек, потоковый парсер (resync после мусора).
// Golden-байты — см. также test_net_golden.cpp и
// tools/blimpnet/tests/test_golden.py (байты обязаны совпадать).

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

Frame sample_frame()
{
    Frame f;
    f.set_need_ack(true);
    f.src = 0x1234;
    f.dst = 0x0042;
    f.ttl = 7;
    f.type = kMsgTelemetry;
    f.seq = 0xBEEF;
    f.len = 5;
    const uint8_t payload[5] = {0xDE, 0xAD, 0xBE, 0xEF, 0x7E};
    std::memcpy(f.payload, payload, sizeof payload);
    return f;
}

}  // namespace

TEST(crc16_ccitt_false_known_answer)
{
    // CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF): "123456789" -> 0x29B1.
    const uint8_t check[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc16_ccitt_false(check, sizeof check) == 0x29B1);
    CHECK(crc16_ccitt_false(nullptr, 0) == 0xFFFF);
    // Побайтовое обновление эквивалентно буферному.
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < sizeof check; ++i) {
        crc = crc16_ccitt_false_update(crc, check[i]);
    }
    CHECK(crc == 0x29B1);
}

TEST(encode_decode_roundtrip)
{
    const Frame f = sample_frame();
    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);

    CHECK(n == kHeaderLen + f.len + kCrcLen);
    CHECK(buf[kOffSync] == kSyncByte);
    CHECK(buf[kOffLen] == 5);

    Frame g;
    CHECK(decode_frame(buf, n, &g));
    CHECK(g.ver_flags == f.ver_flags);
    CHECK(g.need_ack());
    CHECK(!g.is_fragment());
    CHECK(g.src == 0x1234);
    CHECK(g.dst == 0x0042);
    CHECK(g.ttl == 7);
    CHECK(g.type == kMsgTelemetry);
    CHECK(g.seq == 0xBEEF);
    CHECK(g.len == 5);
    CHECK(std::memcmp(g.payload, f.payload, f.len) == 0);
}

TEST(encode_empty_payload)
{
    Frame f;
    f.src = 1;
    f.dst = kNodeBroadcast;
    f.ttl = 1;
    f.type = kMsgAck;
    f.seq = 0;
    f.len = 0;

    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);
    CHECK(n == kHeaderLen + kCrcLen);

    Frame g;
    CHECK(decode_frame(buf, n, &g));
    CHECK(g.len == 0);
    CHECK(g.type == kMsgAck);
}

TEST(encode_max_payload)
{
    Frame f;
    f.src = 2;
    f.dst = 3;
    f.ttl = 4;
    f.type = kMsgLog;
    f.seq = 0x1234;
    f.len = kMaxPayload;
    for (size_t i = 0; i < kMaxPayload; ++i) {
        f.payload[i] = static_cast<uint8_t>(i);
    }

    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);
    CHECK(n == kHeaderLen + kMaxPayload + kCrcLen);  // кадр v0 — до 253 Б

    Frame g;
    CHECK(decode_frame(buf, n, &g));
    CHECK(g.len == kMaxPayload);
    CHECK(std::memcmp(g.payload, f.payload, kMaxPayload) == 0);
}

TEST(encode_rejects_bad_input)
{
    Frame f;
    f.len = kMaxPayload + 1;
    uint8_t buf[kMaxFrameLen];
    CHECK(encode_frame(f, buf, sizeof buf) == 0);

    f.len = 3;
    CHECK(encode_frame(f, buf, 5) == 0);  // cap меньше кадра
    CHECK(encode_frame(f, nullptr, sizeof buf) == 0);
}

TEST(decode_rejects_corruption)
{
    Frame f = sample_frame();
    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);

    Frame g;
    uint8_t bad[kMaxFrameLen];

    std::memcpy(bad, buf, n);
    bad[kOffSync] = 0x00;
    CHECK(!decode_frame(bad, n, &g));

    std::memcpy(bad, buf, n);
    bad[n - 1] ^= 0xFF;  // битая CRC
    CHECK(!decode_frame(bad, n, &g));

    CHECK(!decode_frame(buf, n - 1, &g));   // обрезан
    CHECK(!decode_frame(buf, n + 1, &g));   // лишнее
    CHECK(!decode_frame(buf, 0, &g));
    CHECK(!decode_frame(nullptr, n, &g));

    // Версии 2..3 зарезервированы — кадр отбрасывается. (Миграция v1:
    // версия 1 теперь валидна и разбирается как v1-раскладка — см.
    // test_net_v1; поведение v0 для версии 0 не изменилось.)
    for (uint8_t ver = 2; ver <= 3; ++ver) {
        std::memcpy(bad, buf, n);
        bad[kOffVerFlags] = static_cast<uint8_t>(ver << kVersionShift);
        const uint16_t crc = crc16_ccitt_false(bad, kHeaderLen + 5);
        bad[n - 2] = static_cast<uint8_t>(crc & 0xFF);
        bad[n - 1] = static_cast<uint8_t>(crc >> 8);
        CHECK(!decode_frame(bad, n, &g));
    }
}

TEST(parser_single_frame)
{
    Parser p;
    Frame f = sample_frame();
    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);

    p.feed(buf, n);
    Frame g;
    CHECK(p.pop(&g));
    CHECK(g.src == 0x1234);
    CHECK(g.seq == 0xBEEF);
    CHECK(!p.pop(&g));
    CHECK(p.stats().frames_ok == 1);
    CHECK(p.stats().crc_errors == 0);
}

TEST(parser_resync_after_garbage)
{
    Parser p;
    Frame f = sample_frame();
    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);

    const uint8_t junk[4] = {0x00, 0x13, 0xAA - 1, 0xFF};  // и 0xAA-1 = 0xA9
    p.feed(junk, sizeof junk);
    p.feed(buf, n);

    Frame g;
    CHECK(p.pop(&g));
    CHECK(g.src == 0x1234);
    CHECK(!p.pop(&g));
    CHECK(p.stats().junk_bytes == sizeof junk);
    CHECK(p.stats().frames_ok == 1);
}

TEST(parser_resync_after_bad_crc)
{
    Parser p;
    Frame f = sample_frame();
    uint8_t buf[kMaxFrameLen];
    size_t n = encode_frame(f, buf, sizeof buf);

    uint8_t bad[kMaxFrameLen];
    std::memcpy(bad, buf, n);
    bad[n - 1] ^= 0x55;  // ломаем CRC первого кадра
    p.feed(bad, n);
    Frame g;
    CHECK(!p.pop(&g));
    CHECK(p.stats().crc_errors == 1);

    // Сразу за битым кадром — хороший: парсер находит его внутри «отброшенного».
    p.feed(buf, n);
    CHECK(p.pop(&g));
    CHECK(g.seq == 0xBEEF);
    CHECK(!p.pop(&g));
}

TEST(parser_resync_inside_discarded_frame)
{
    Parser p;
    Frame f = sample_frame();
    uint8_t good[kMaxFrameLen];
    const size_t n = encode_frame(f, good, sizeof good);

    // Мусорный кандидат: sync + заголовок с len=20 (кандидат 33 байта); внутрь
    // его payload (со смещения 11) вложен валидный кадр. CRC кандидата не
    // сойдётся — парсер отбросит его и найдёт валидный кадр по sync внутри.
    uint8_t stream[64] = {};
    stream[0] = kSyncByte;
    stream[1] = 0x00;
    stream[kOffLen] = 20;  // кандидат: 11 + 20 + 2 = 33 байта
    std::memcpy(stream + 11, good, n);
    p.feed(stream, 33);

    Frame g;
    CHECK(p.pop(&g));
    CHECK(g.src == 0x1234);
    CHECK(g.seq == 0xBEEF);
    CHECK(p.stats().crc_errors == 1);
}

TEST(parser_byte_by_byte_and_back_to_back)
{
    Parser p;
    Frame f1 = sample_frame();
    Frame f2 = sample_frame();
    f2.seq = 0x0001;
    f2.set_need_ack(false);
    f2.len = 0;

    uint8_t buf[2 * kMaxFrameLen];
    const size_t n1 = encode_frame(f1, buf, sizeof buf);
    const size_t n2 = encode_frame(f2, buf + n1, sizeof buf - n1);

    // Побайтово, кадры подряд: оба собираются.
    for (size_t i = 0; i < n1 + n2; ++i) {
        p.feed(buf[i]);
    }
    Frame g;
    CHECK(p.pop(&g));
    CHECK(g.seq == 0xBEEF);
    CHECK(p.pop(&g));
    CHECK(g.seq == 0x0001);
    CHECK(!p.pop(&g));
    CHECK(p.stats().frames_ok == 2);
}

TEST(parser_ignores_sync_bytes_in_payload)
{
    // Payload, полный 0xAA, не сбивает парсер: кадр разбирается по длине.
    Frame f;
    f.src = 9;
    f.dst = 8;
    f.ttl = 3;
    f.type = kMsgLog;
    f.seq = 77;
    f.len = 32;
    for (size_t i = 0; i < f.len; ++i) {
        f.payload[i] = kSyncByte;
    }
    uint8_t buf[kMaxFrameLen];
    const size_t n = encode_frame(f, buf, sizeof buf);

    Parser p;
    p.feed(buf, n);
    Frame g;
    CHECK(p.pop(&g));
    CHECK(g.seq == 77);
    CHECK(g.len == 32);
    CHECK(!p.pop(&g));
    CHECK(p.stats().crc_errors == 0);
}

TEST(parser_queue_keeps_all_frames)
{
    // Больше кадров, чем очередь: ничего не теряется.
    Parser p;
    uint8_t buf[kMaxFrameLen * 8];
    size_t total = 0;
    for (uint16_t i = 0; i < 8; ++i) {
        Frame f;
        f.src = 1;
        f.dst = 2;
        f.ttl = 4;
        f.type = kMsgTelemetry;
        f.seq = i;
        f.len = 1;
        f.payload[0] = static_cast<uint8_t>(i);
        total += encode_frame(f, buf + total, sizeof buf - total);
    }
    p.feed(buf, total);

    Frame g;
    for (uint16_t i = 0; i < 8; ++i) {
        CHECK(p.pop(&g));
        CHECK(g.seq == i);
    }
    CHECK(!p.pop(&g));
}

int main()
{
    return testfw::run_all();
}
