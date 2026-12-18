"""Тесты CRSF-декодера (crsf)."""

import _ctx  # noqa: F401
import unittest

import crsf


def make_frame(frame_type: int, payload: bytes) -> bytes:
    body = bytes([frame_type]) + payload
    length = len(body) + 1  # type+payload+crc
    return bytes([0xC8, length]) + body + bytes([crsf.crc8(body)])


class TestCrc8(unittest.TestCase):
    def test_known_values(self):
        # CRC-8/MAXIM-DALLAS (poly 0xD5): проверочные значения
        self.assertEqual(crsf.crc8(b""), 0)
        self.assertEqual(crsf.crc8(b"\x00"), 0x00)
        self.assertEqual(crsf.crc8(b"\x01\x02"), crsf.crc8(bytes([1, 2])))
        # самопроверка: crc(frame без последнего байта) == последний байт
        frame = make_frame(0x14, bytes(range(10)))
        self.assertEqual(crsf.crc8(frame[2:-1]), frame[-1])


class TestParser(unittest.TestCase):
    def test_single_frame(self):
        parser = crsf.CrsfParser()
        payload = bytes(range(10))
        frames = parser.feed(make_frame(crsf.FRAME_LINK_STATISTICS, payload))
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].frame_type, crsf.FRAME_LINK_STATISTICS)
        self.assertEqual(frames[0].payload, payload)
        self.assertEqual(frames[0].name, "LINK")

    def test_split_across_feeds(self):
        parser = crsf.CrsfParser()
        raw = make_frame(0x16, bytes(22)) + make_frame(0x08, bytes(8))
        frames = []
        for i in range(0, len(raw), 3):
            frames += parser.feed(raw[i:i + 3])
        self.assertEqual([f.frame_type for f in frames], [0x16, 0x08])
        self.assertEqual(parser.bad_crc, 0)

    def test_garbage_resync(self):
        parser = crsf.CrsfParser()
        raw = b"\x00\xff\x13garbage" + make_frame(0x02, bytes(15))
        frames = parser.feed(raw)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].frame_type, 0x02)
        self.assertGreater(parser.resyncs, 0)

    def test_bad_crc_counted(self):
        parser = crsf.CrsfParser()
        raw = bytearray(make_frame(0x14, bytes(10)))
        raw[-1] ^= 0xFF
        frames = parser.feed(bytes(raw))
        self.assertEqual(frames, [])
        self.assertEqual(parser.bad_crc, 1)

    def test_still_alive_after_bad_crc(self):
        parser = crsf.CrsfParser()
        bad = bytearray(make_frame(0x14, bytes(10)))
        bad[-1] ^= 0xFF
        good = make_frame(0x16, bytes(22))
        frames = parser.feed(bytes(bad) + good)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].frame_type, 0x16)

    def test_two_sync_flavours(self):
        parser = crsf.CrsfParser()
        raw = bytes([0xEE]) + make_frame(0x08, bytes(8))[1:]
        frames = parser.feed(raw)
        self.assertEqual(len(frames), 1)


class TestLinkStats(unittest.TestCase):
    def test_decode(self):
        payload = bytes([
            90, 88,    # uplink rssi ant1/ant2 (в кадре со знаком минус)
            97,        # LQ %
            0xF6,      # SNR = -10 (int8)
            0, 2, 3,   # active ant, rf mode, tx power
            70, 95, 8, # downlink rssi, lq, snr
        ])
        frames = crsf.CrsfParser().feed(make_frame(crsf.FRAME_LINK_STATISTICS, payload))
        stats = crsf.decode_link_stats(frames[0])
        self.assertEqual(stats.uplink_rssi1, -90)
        self.assertEqual(stats.uplink_rssi2, -88)
        self.assertEqual(stats.uplink_lq, 97)
        self.assertEqual(stats.uplink_snr, -10)
        self.assertEqual(stats.downlink_rssi, -70)
        self.assertEqual(stats.downlink_lq, 95)

    def test_wrong_type_returns_none(self):
        frames = crsf.CrsfParser().feed(make_frame(0x08, bytes(8)))
        self.assertIsNone(crsf.decode_link_stats(frames[0]))


if __name__ == "__main__":
    unittest.main()
