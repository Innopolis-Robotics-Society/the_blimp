"""Тесты кодека blimpnet: CRC, кодирование/декодирование, потоковый парсер."""

import unittest

from tools.blimpnet.codec import (
    FLAG_FRAGMENT,
    FLAG_NEED_ACK,
    HEADER_LEN,
    MAX_FRAME_LEN_V0,
    MAX_PAYLOAD,
    VERSION_SHIFT,
    Frame,
    MsgType,
    StreamParser,
    crc16_ccitt_false,
    decode_frame,
    encode_frame,
)


def sample_frame() -> Frame:
    return Frame(ver_flags=FLAG_NEED_ACK, src=0x1234, dst=0x0042, ttl=7,
                 type=MsgType.TELEMETRY, seq=0xBEEF,
                 payload=bytes([0xDE, 0xAD, 0xBE, 0xEF, 0x7E]))


class TestCrc16(unittest.TestCase):
    def test_known_answer(self):
        # CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
        self.assertEqual(crc16_ccitt_false(b"123456789"), 0x29B1)
        self.assertEqual(crc16_ccitt_false(b""), 0xFFFF)


class TestEncodeDecode(unittest.TestCase):
    def test_roundtrip(self):
        f = sample_frame()
        raw = encode_frame(f)
        self.assertEqual(len(raw), HEADER_LEN + f.len + 2)
        g = decode_frame(raw)
        self.assertIsNotNone(g)
        self.assertEqual(g.ver_flags, f.ver_flags)
        self.assertTrue(g.need_ack)
        self.assertFalse(g.is_fragment)
        self.assertEqual(g.src, 0x1234)
        self.assertEqual(g.dst, 0x0042)
        self.assertEqual(g.ttl, 7)
        self.assertEqual(g.type, MsgType.TELEMETRY)
        self.assertEqual(g.seq, 0xBEEF)
        self.assertEqual(g.payload, f.payload)

    def test_empty_payload(self):
        f = Frame(src=1, dst=0xFFFF, ttl=1, type=MsgType.ACK, seq=0)
        g = decode_frame(encode_frame(f))
        self.assertEqual(g.payload, b"")

    def test_max_payload(self):
        payload = bytes(i & 0xFF for i in range(MAX_PAYLOAD))
        f = Frame(src=2, dst=3, ttl=4, type=MsgType.LOG, seq=0x1234, payload=payload)
        raw = encode_frame(f)
        self.assertEqual(len(raw), MAX_FRAME_LEN_V0)  # кадр v0 — до 253 Б
        self.assertEqual(decode_frame(raw).payload, payload)

    def test_encode_rejects_oversize(self):
        f = Frame(payload=b"\x00" * (MAX_PAYLOAD + 1))
        with self.assertRaises(ValueError):
            encode_frame(f)

    def test_decode_rejects_corruption(self):
        raw = bytearray(encode_frame(sample_frame()))
        n = len(raw)

        bad = bytearray(raw)
        bad[0] = 0x00
        self.assertIsNone(decode_frame(bytes(bad)))

        bad = bytearray(raw)
        bad[-1] ^= 0xFF
        self.assertIsNone(decode_frame(bytes(bad)))

        self.assertIsNone(decode_frame(bytes(raw[:-1])))
        self.assertIsNone(decode_frame(bytes(raw) + b"\x00"))
        self.assertIsNone(decode_frame(b""))

    def test_decode_rejects_reserved_version(self):
        # Миграция v1: версия 1 теперь валидна (v1-раскладка — см.
        # test_v1_codec); версии 2..3 зарезервированы и отбрасываются.
        for ver in (2, 3):
            raw = bytearray(encode_frame(sample_frame()))
            raw[1] = ver << VERSION_SHIFT
            crc = crc16_ccitt_false(bytes(raw[:-2]))
            raw[-2:] = crc.to_bytes(2, "little")
            self.assertIsNone(decode_frame(bytes(raw)))

    def test_flags(self):
        f = Frame()
        f.need_ack = True
        f.is_fragment = True
        self.assertEqual(f.ver_flags & FLAG_NEED_ACK, FLAG_NEED_ACK)
        self.assertEqual(f.ver_flags & FLAG_FRAGMENT, FLAG_FRAGMENT)
        f.need_ack = False
        self.assertFalse(f.need_ack)
        self.assertTrue(f.is_fragment)


class TestStreamParser(unittest.TestCase):
    def test_single_frame(self):
        parser = StreamParser()
        frames = parser.feed(encode_frame(sample_frame()))
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].src, 0x1234)
        self.assertEqual(parser.stats.frames_ok, 1)

    def test_resync_after_garbage(self):
        parser = StreamParser()
        frames = parser.feed(b"\x00\x13\xa9\xff" + encode_frame(sample_frame()))
        self.assertEqual(len(frames), 1)
        self.assertEqual(parser.stats.junk_bytes, 4)

    def test_resync_after_bad_crc(self):
        parser = StreamParser()
        bad = bytearray(encode_frame(sample_frame()))
        bad[-1] ^= 0x55
        self.assertEqual(parser.feed(bytes(bad)), [])
        self.assertEqual(parser.stats.crc_errors, 1)
        # Хороший кадр сразу за битым.
        frames = parser.feed(encode_frame(sample_frame()))
        self.assertEqual(len(frames), 1)

    def test_resync_inside_discarded_frame(self):
        # Мусорный кандидат (sync + len=20, всего 33 байта); валидный кадр
        # вложен внутрь его payload. Кандидат падает по CRC — кадр найден.
        good = encode_frame(sample_frame())
        stream = bytearray(33)
        stream[0] = 0xAA
        stream[10] = 20
        stream[11:11 + len(good)] = good
        parser = StreamParser()
        frames = parser.feed(bytes(stream))
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].src, 0x1234)
        self.assertEqual(parser.stats.crc_errors, 1)

    def test_byte_by_byte(self):
        raw = encode_frame(sample_frame()) + encode_frame(
            Frame(src=1, dst=2, ttl=3, type=MsgType.LOG, seq=7, payload=b"\x2a"))
        parser = StreamParser()
        frames = []
        for i in range(len(raw)):
            frames.extend(parser.feed(raw[i:i + 1]))
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0].seq, 0xBEEF)
        self.assertEqual(frames[1].seq, 7)

    def test_sync_bytes_in_payload(self):
        f = Frame(src=9, dst=8, ttl=3, type=MsgType.LOG, seq=77,
                  payload=b"\xaa" * 32)
        parser = StreamParser()
        frames = parser.feed(encode_frame(f))
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].payload, f.payload)
        self.assertEqual(parser.stats.crc_errors, 0)


if __name__ == "__main__":
    unittest.main()
