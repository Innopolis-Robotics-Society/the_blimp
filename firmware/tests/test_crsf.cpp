// Тесты парсера CRSF (src/core/rc/crsf.*).
//
// Все контрольные (golden) значения зафиксированы как константы и вычислены
// независимо от реализации: CRC8/DVB-S2 проверен по стандартному check value
// «123456789» -> 0xBC, байты кадров и ожидаемые значения каналов — эталонные
// вектора (см. комментарии к каждому тесту).

#include "test_framework.hpp"

#include "core/rc/crsf.hpp"

using blimp::rc::crc8_dvb_s2;
using blimp::rc::crc8_dvb_s2_update;
using blimp::rc::decode_link_statistics;
using blimp::rc::decode_rc_channels;
using blimp::rc::kFrameTypeLinkStatistics;
using blimp::rc::kFrameTypeRcChannels;
using blimp::rc::kRcChannelsPayloadLen;
using blimp::rc::LinkStatistics;
using blimp::rc::Parser;
using blimp::rc::RcChannels;

namespace {

using Event = Parser::Event;

// Мини-кадр (используется в roundtrip/resync-тестах):
//   C8 sync | 04 len | 02 type | AA BB payload | 19 crc
// crc = CRC8/DVB-S2(type + payload) = 0x19 (golden).
const uint8_t kGoodFrame[] = {0xC8, 0x04, 0x02, 0xAA, 0xBB, 0x19};

// Подать буфер побайтно; вернуть событие последнего байта.
Event feed_all(Parser &p, const uint8_t *data, size_t len)
{
    Event last = Event::None;
    for (size_t i = 0; i < len; ++i) {
        last = p.feed(data[i]);
    }
    return last;
}

}  // namespace

/* ==================== CRC8/DVB-S2 ==================== */

TEST(crc8_dvb_s2_golden_vectors)
{
    // Эталонные вектора CRC8/DVB-S2 (poly 0xD5, init 0x00):
    // пустой вход -> 0x00; один нулевой байт -> 0x00;
    // стандартный check value «123456789» -> 0xBC.
    const uint8_t zero[] = {0x00};
    CHECK(crc8_dvb_s2(zero, 0) == 0x00);
    CHECK(crc8_dvb_s2(zero, 1) == 0x00);

    const uint8_t digits[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc8_dvb_s2(digits, sizeof(digits)) == 0xBC);

    // CRC кадра CRSF считается по type + payload: {0x16, 0x00} -> 0x8A.
    const uint8_t type_payload[] = {0x16, 0x00};
    CHECK(crc8_dvb_s2(type_payload, sizeof(type_payload)) == 0x8A);

    // CRC мини-кадра: type + payload = {02 AA BB} -> 0x19 (байт в kGoodFrame).
    CHECK(crc8_dvb_s2(kGoodFrame + 2, 3) == 0x19);
}

TEST(crc8_incremental_matches_one_shot)
{
    const uint8_t data[] = {0x16, 0x00, 0xFF, 0x01, 0x02, 0x03, 0xC8, 0x55};
    uint8_t crc = 0x00;
    for (size_t i = 0; i < sizeof(data); ++i) {
        crc = crc8_dvb_s2_update(crc, data[i]);
    }
    CHECK(crc == crc8_dvb_s2(data, sizeof(data)));
}

/* ==================== Roundtrip: собрал кадр -> распарсил ==================== */

TEST(roundtrip_frame_byte_at_a_time)
{
    Parser p;
    for (size_t i = 0; i < sizeof(kGoodFrame); ++i) {
        const Event ev = p.feed(kGoodFrame[i]);
        if (i + 1 < sizeof(kGoodFrame)) {
            CHECK(ev == Event::None);  // кадр не готов до последнего байта
        } else {
            CHECK(ev == Event::FrameReady);
        }
    }
    CHECK(p.frame_type() == 0x02);
    CHECK(p.payload_size() == 2);
    CHECK(p.payload()[0] == 0xAA);
    CHECK(p.payload()[1] == 0xBB);
    CHECK(p.stats().frames_ok == 1);
    CHECK(p.stats().crc_errors == 0);
    CHECK(p.stats().length_errors == 0);
}

TEST(roundtrip_several_frames_back_to_back)
{
    Parser p;
    for (int i = 0; i < 3; ++i) {
        CHECK(feed_all(p, kGoodFrame, sizeof(kGoodFrame)) == Event::FrameReady);
    }
    CHECK(p.stats().frames_ok == 3);
    CHECK(p.stats().bytes == 3 * sizeof(kGoodFrame));
}

/* ==================== Битый CRC -> reject + resync ==================== */

TEST(bad_crc_rejected_then_resync)
{
    // Тот же мини-кадр, но crc-байт испорчен: 1A вместо 19.
    const uint8_t bad[] = {0xC8, 0x04, 0x02, 0xAA, 0xBB, 0x1A};

    Parser p;
    CHECK(feed_all(p, bad, sizeof(bad)) == Event::BadCrc);

    // После ошибки парсер пере-синхронизируется и принимает валидный кадр.
    CHECK(feed_all(p, kGoodFrame, sizeof(kGoodFrame)) == Event::FrameReady);
    CHECK(p.frame_type() == 0x02);
    CHECK(p.payload()[0] == 0xAA);
    CHECK(p.stats().crc_errors == 1);
    CHECK(p.stats().frames_ok == 1);
}

TEST(bad_length_rejected_then_resync)
{
    Parser p;
    // len = 1 (< минимума 2) -> BadLength.
    const uint8_t too_short[] = {0xC8, 0x01};
    CHECK(feed_all(p, too_short, sizeof(too_short)) == Event::BadLength);
    // len = 63 (> максимума 62) -> BadLength.
    const uint8_t too_long[] = {0xC8, 0x3F};
    CHECK(feed_all(p, too_long, sizeof(too_long)) == Event::BadLength);

    CHECK(feed_all(p, kGoodFrame, sizeof(kGoodFrame)) == Event::FrameReady);
    CHECK(p.stats().length_errors == 2);
    CHECK(p.stats().crc_errors == 0);
    CHECK(p.stats().frames_ok == 1);
}

/* ==================== Мусор перед валидным кадром ==================== */

TEST(garbage_before_valid_frame)
{
    const uint8_t garbage[] = {0x00, 0xFF, 0x55, 0x13, 0x22, 0x7E};
    Parser p;
    for (size_t i = 0; i < sizeof(garbage); ++i) {
        CHECK(p.feed(garbage[i]) == Event::None);
    }
    CHECK(feed_all(p, kGoodFrame, sizeof(kGoodFrame)) == Event::FrameReady);
    CHECK(p.frame_type() == 0x02);
    CHECK(p.stats().frames_ok == 1);
    CHECK(p.stats().crc_errors == 0);
    CHECK(p.stats().length_errors == 0);
}

TEST(garbage_with_fake_sync_recovers_whole_frame)
{
    // Мусор содержит «правдоподобный» кадр-химеру: sync + len=2 + байт данных.
    // Кандидат съедает sync и len настоящего кадра как свои type/payload/crc,
    // но парсер обязан пере-синхронизироваться и восстановить кадр целиком.
    const uint8_t chaff[] = {0xC8, 0x02, 0x13};
    Parser p;
    CHECK(feed_all(p, chaff, sizeof(chaff)) == Event::None);
    CHECK(feed_all(p, kGoodFrame, sizeof(kGoodFrame)) == Event::FrameReady);
    CHECK(p.frame_type() == 0x02);
    CHECK(p.payload_size() == 2);
    CHECK(p.payload()[0] == 0xAA);
    CHECK(p.payload()[1] == 0xBB);
    CHECK(p.stats().frames_ok == 1);
    CHECK(p.stats().crc_errors == 1);
}

TEST(resync_inside_dropped_frame)
{
    // Кандидат с мусорной длиной [C8][30] + 46 байт мусора «съедает» начало
    // валидного кадра (его sync и len попадают в тело кандидата). Скользящий
    // поиск sync внутри отброшенного кадра должен вернуть кадр без потерь.
    // (CRC мусорного кандидата = 0xBA != 0x04 — детерминированно.)
    const uint8_t prefix[] = {0xC8, 0x30, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
                              0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
                              0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
                              0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
                              0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
                              0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11};

    Parser p;
    CHECK(feed_all(p, prefix, sizeof(prefix)) == Event::None);
    // Кандидату не хватает 2 байт: ими становятся sync и len настоящего кадра
    // (0-й и 1-й байты kGoodFrame) — они съедаются как тело мусорного кадра.
    CHECK(p.feed(kGoodFrame[0]) == Event::None);
    CHECK(p.feed(kGoodFrame[1]) == Event::BadCrc);
    CHECK(feed_all(p, kGoodFrame + 2, sizeof(kGoodFrame) - 2) == Event::FrameReady);
    CHECK(p.frame_type() == 0x02);
    CHECK(p.payload()[0] == 0xAA);
    CHECK(p.payload()[1] == 0xBB);
    CHECK(p.stats().crc_errors == 1);
    CHECK(p.stats().frames_ok == 1);
}

/* ==================== RC-каналы (кадр 0x16) ==================== */

TEST(rc_channels_golden_packed_vector)
{
    // Golden-кадр 0x16 собран руками: 16 каналов x 11 бит packed little-endian
    // (22 байта payload), crc = CRC8/DVB-S2(type + payload) = 0x1A.
    //
    // Исходные raw-значения каналов (0..2047; 172..1811 — штатный ход ручки):
    //   172, 1811, 991, 500, 1500, 2047, 0, 300, 600, 900, 1200, 1500, 1700,
    //   1811, 172, 992
    // raw вне 172..1811 (0 и 2047) ограничиваются до краёв диапазона.
    const uint8_t frame[] = {
        0xC8, 0x18, 0x16,
        0xAC, 0x98, 0xF8, 0xF7, 0xE8, 0xC3, 0xDD, 0xFF,
        0x03, 0x80, 0x25, 0x58, 0x22, 0x1C, 0x2C, 0xB9,
        0x4B, 0xEA, 0x89, 0xB3, 0x02, 0x7C,
        0x1A,
    };

    Parser p;
    for (size_t i = 0; i < sizeof(frame); ++i) {
        const Event ev = p.feed(frame[i]);
        CHECK(ev == (i + 1 < sizeof(frame) ? Event::None : Event::FrameReady));
    }
    CHECK(p.frame_type() == kFrameTypeRcChannels);
    CHECK(p.payload_size() == kRcChannelsPayloadLen);

    RcChannels ch;
    CHECK(decode_rc_channels(p.payload(), p.payload_size(), &ch));

    // Эталон: raw 172..1811 -> us 988..2012 (с округлением), norm = (us-1500)/512.
    const uint16_t us_golden[RcChannels::kCount] = {
        988, 2012, 1500, 1193, 1818, 2012, 988, 1068,
        1255, 1443, 1630, 1818, 1943, 2012, 988, 1500,
    };
    const float norm_golden[RcChannels::kCount] = {
        -1.0f,          1.0f,        0.0f,          -0.599609375f,
        0.62109375f,    1.0f,       -1.0f,          -0.84375f,
        -0.478515625f, -0.111328125f, 0.25390625f,   0.62109375f,
        0.865234375f,   1.0f,       -1.0f,           0.0f,
    };
    for (size_t i = 0; i < RcChannels::kCount; ++i) {
        CHECK(ch.us[i] == us_golden[i]);
        CHECK_NEAR(ch.norm[i], norm_golden[i], 1e-6);
    }
}

TEST(rc_channels_wrong_length_rejected)
{
    const uint8_t payload[kRcChannelsPayloadLen] = {};
    RcChannels ch;
    CHECK(!decode_rc_channels(payload, kRcChannelsPayloadLen - 1, &ch));
    CHECK(!decode_rc_channels(payload, kRcChannelsPayloadLen + 1, &ch));
    CHECK(!decode_rc_channels(payload, kRcChannelsPayloadLen, nullptr));
    CHECK(!decode_rc_channels(nullptr, kRcChannelsPayloadLen, &ch));
}

/* ==================== Link statistics (кадр 0x14) ==================== */

TEST(link_statistics_golden)
{
    // Golden-кадр 0x14 (payload 10 байт), crc = 0xF2:
    //   rssi1=100, rssi2=90, lq=95, snr=+11, ant=1, rf=2, txp=3,
    //   dn_rssi=80, dn_lq=90, dn_snr=-5 (0xFB).
    const uint8_t frame[] = {0xC8, 0x0C, 0x14, 0x64, 0x5A, 0x5F, 0x0B,
                             0x01, 0x02, 0x03, 0x50, 0x5A, 0xFB, 0xF2};

    Parser p;
    CHECK(feed_all(p, frame, sizeof(frame)) == Event::FrameReady);
    CHECK(p.frame_type() == kFrameTypeLinkStatistics);
    CHECK(p.payload_size() == blimp::rc::kLinkStatisticsPayloadLen);

    LinkStatistics ls;
    CHECK(decode_link_statistics(p.payload(), p.payload_size(), &ls));
    CHECK(ls.uplink_rssi_1 == 100);
    CHECK(ls.uplink_rssi_2 == 90);
    CHECK(ls.uplink_lq == 95);
    CHECK(ls.uplink_snr == 11);
    CHECK(ls.active_antenna == 1);
    CHECK(ls.rf_mode == 2);
    CHECK(ls.uplink_tx_power == 3);
    CHECK(ls.downlink_rssi == 80);
    CHECK(ls.downlink_lq == 90);
    CHECK(ls.downlink_snr == -5);

    // Неверная длина payload -> отказ, out не заполняется.
    LinkStatistics untouched;
    CHECK(!decode_link_statistics(p.payload(), 9, &untouched));
    CHECK(!decode_link_statistics(p.payload(), 11, nullptr));
}

/* ==================== Прочее ==================== */

TEST(parser_reset_clears_state_and_stats)
{
    Parser p;
    for (size_t i = 0; i < 3; ++i) {
        CHECK(p.feed(kGoodFrame[i]) == Event::None);
    }
    p.reset();

    // Хвост старого кадра после сброса — мусор: кадр не собирается.
    CHECK(feed_all(p, kGoodFrame + 3, sizeof(kGoodFrame) - 3) == Event::None);
    CHECK(p.stats().bytes == 3);  // только хвост, счётчики обнулены

    // Полный кадр после сброса принимается заново.
    CHECK(feed_all(p, kGoodFrame, sizeof(kGoodFrame)) == Event::FrameReady);
    CHECK(p.stats().frames_ok == 1);
    CHECK(p.stats().crc_errors == 0);
    CHECK(p.stats().length_errors == 0);
}

int main()
{
    return testfw::run_all();
}
