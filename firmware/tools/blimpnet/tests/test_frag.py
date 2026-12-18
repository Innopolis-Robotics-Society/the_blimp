"""Тесты фрагментации blimpnet: нарезка, сборка, мусор.

Сценарии 1:1 с tests/test_net_frag.cpp.
"""

import unittest

from tools.blimpnet.codec import FLAG_FRAGMENT, Frame, MsgType, decode_frame, encode_frame
from tools.blimpnet.frag import (
    FRAG_CHUNK_SIZE,
    FRAG_HEADER_LEN,
    MAX_FRAGMENTS,
    MAX_MESSAGE_LEN,
    Reassembler,
    frag_count,
    make_frag_payload,
    parse_frag_payload,
)
from tools.blimpnet.memnet import Fanout, Medium
from tools.blimpnet.router import NetConfig, Router


class TxLog:
    """Транспорт-перехватчик: складывает все исходящие кадры."""

    def __init__(self) -> None:
        self.frames: list[bytes] = []

    def send_frame(self, frame: bytes) -> bool:
        self.frames.append(bytes(frame))
        return True


def pattern(length: int) -> bytes:
    return bytes((i * 7 + 3) & 0xFF for i in range(length))


class TestFragFormat(unittest.TestCase):
    def test_frag_count_math(self):
        self.assertEqual(frag_count(1), 1)
        self.assertEqual(frag_count(FRAG_CHUNK_SIZE), 1)
        self.assertEqual(frag_count(FRAG_CHUNK_SIZE + 1), 2)
        self.assertEqual(frag_count(2 * FRAG_CHUNK_SIZE), 2)
        self.assertEqual(frag_count(2 * FRAG_CHUNK_SIZE + 1), 3)
        self.assertEqual(frag_count(MAX_MESSAGE_LEN), MAX_FRAGMENTS)

    def test_frag_payload_layout(self):
        data = pattern(240)
        # 240 байт -> 2 фрагмента; idx=1 — последний (короткий чанк).
        p0 = make_frag_payload(MsgType.MISSION, data, 0)
        p1 = make_frag_payload(MsgType.MISSION, data, 1)
        self.assertEqual(p0[:3], bytes([MsgType.MISSION, 0, 2]))
        self.assertEqual(p1[:3], bytes([MsgType.MISSION, 1, 2]))
        self.assertEqual(len(p0), FRAG_HEADER_LEN + FRAG_CHUNK_SIZE)
        self.assertEqual(len(p1), FRAG_HEADER_LEN + (240 - FRAG_CHUNK_SIZE))
        self.assertEqual(p0[FRAG_HEADER_LEN:], data[:FRAG_CHUNK_SIZE])
        self.assertEqual(p1[FRAG_HEADER_LEN:], data[FRAG_CHUNK_SIZE:])

    def test_parse_rejects_malformed(self):
        self.assertIsNone(parse_frag_payload(Frame()))  # нет флага fragment
        f = Frame(type=MsgType.MISSION, payload=bytes([MsgType.MISSION, 9, 3]))
        f.is_fragment = True
        self.assertIsNone(parse_frag_payload(f))  # idx >= total
        f = Frame(type=MsgType.MISSION, payload=bytes([MsgType.LOG, 0, 3, 1]))
        f.is_fragment = True
        self.assertIsNone(parse_frag_payload(f))  # type не совпадает с кадром
        # Не-последний чанк должен быть полной длины.
        f = Frame(type=MsgType.MISSION, payload=bytes([MsgType.MISSION, 0, 3, 1, 2]))
        f.is_fragment = True
        self.assertIsNone(parse_frag_payload(f))

    def test_make_frag_payload_rejects(self):
        with self.assertRaises(ValueError):
            make_frag_payload(MsgType.MISSION, b"", 0)
        with self.assertRaises(ValueError):
            make_frag_payload(MsgType.MISSION, b"\x00" * (MAX_MESSAGE_LEN + 1), 0)
        with self.assertRaises(ValueError):
            make_frag_payload(MsgType.MISSION, pattern(600), 3)  # idx из 3 фр.


class TestSendLong(unittest.TestCase):
    def test_splits_into_fragments(self):
        tx = TxLog()
        a = Router(NetConfig(node_id=1), tx)
        data = pattern(600)
        self.assertNotEqual(a.send_long(2, MsgType.MISSION, data), 0xFFFF)
        self.assertEqual(len(tx.frames), 3)
        self.assertEqual(a.stats.frag_sent, 3)

        offset = 0
        for i, raw in enumerate(tx.frames):
            f = decode_frame(raw)
            self.assertTrue(f.is_fragment)
            self.assertEqual(f.type, MsgType.MISSION)
            self.assertEqual(f.payload[:3], bytes([MsgType.MISSION, i, 3]))
            chunk = f.payload[FRAG_HEADER_LEN:]
            self.assertEqual(chunk, data[offset:offset + len(chunk)])
            offset += len(chunk)
        self.assertEqual(offset, len(data))

    def test_small_message_is_plain(self):
        tx = TxLog()
        a = Router(NetConfig(node_id=1), tx)
        a.send_long(2, MsgType.COMMAND, b"\x01\x02\x03\x04")
        self.assertEqual(len(tx.frames), 1)
        self.assertFalse(decode_frame(tx.frames[0]).is_fragment)

    def test_limits(self):
        tx = TxLog()
        a = Router(NetConfig(node_id=1), tx)
        self.assertEqual(
            a.send_long(2, MsgType.MISSION, pattern(MAX_MESSAGE_LEN + 1)), 0xFFFF)
        a.send_long(2, MsgType.MISSION, pattern(MAX_MESSAGE_LEN))
        self.assertEqual(len(tx.frames), MAX_FRAGMENTS)


class TestReassembly(unittest.TestCase):
    def test_out_of_order(self):
        tx = TxLog()
        a = Router(NetConfig(node_id=5), tx)
        data = pattern(600)
        a.send_long(6, MsgType.FILE_CHUNK, data)
        self.assertEqual(len(tx.frames), 3)

        reasm = Reassembler()
        self.assertIsNone(reasm.push(decode_frame(tx.frames[2]), 0))
        self.assertIsNone(reasm.push(decode_frame(tx.frames[1]), 0))
        msg = reasm.push(decode_frame(tx.frames[0]), 0)
        self.assertIsNotNone(msg)
        self.assertEqual(msg.src, 5)
        self.assertEqual(msg.type, MsgType.FILE_CHUNK)
        self.assertEqual(msg.data, data)
        self.assertEqual(reasm.assembled, 1)

    def test_interleaved_senders(self):
        tx_a, tx_d = TxLog(), TxLog()
        a = Router(NetConfig(node_id=5), tx_a)
        d = Router(NetConfig(node_id=6), tx_d)
        data_a, data_d = pattern(500), bytes(255 - (i & 0xFF) for i in range(300))
        a.send_long(7, MsgType.MISSION, data_a)
        d.send_long(7, MsgType.MISSION, data_d)

        reasm = Reassembler()
        self.assertIsNone(reasm.push(decode_frame(tx_a.frames[0]), 0))
        self.assertIsNone(reasm.push(decode_frame(tx_d.frames[0]), 0))
        self.assertIsNone(reasm.push(decode_frame(tx_a.frames[1]), 0))
        msg_d = reasm.push(decode_frame(tx_d.frames[1]), 0)
        msg_a = reasm.push(decode_frame(tx_a.frames[2]), 0)
        self.assertIsNotNone(msg_d)
        self.assertIsNotNone(msg_a)
        self.assertEqual(msg_d.src, 6)
        self.assertEqual(msg_d.data, data_d)
        self.assertEqual(msg_a.src, 5)
        self.assertEqual(msg_a.data, data_a)

    def test_duplicate_fragment_ignored(self):
        tx = TxLog()
        a = Router(NetConfig(node_id=5), tx)
        data = pattern(600)
        a.send_long(6, MsgType.MISSION, data)

        reasm = Reassembler()
        self.assertIsNone(reasm.push(decode_frame(tx.frames[0]), 0))
        self.assertIsNone(reasm.push(decode_frame(tx.frames[0]), 0))  # дубль
        self.assertIsNone(reasm.push(decode_frame(tx.frames[1]), 0))
        msg = reasm.push(decode_frame(tx.frames[2]), 0)
        self.assertIsNotNone(msg)
        self.assertEqual(msg.data, data)
        self.assertEqual(reasm.assembled, 1)

    def test_timeout_evicts_partial(self):
        tx = TxLog()
        a = Router(NetConfig(node_id=5), tx)
        a.send_long(6, MsgType.MISSION, pattern(600))

        reasm = Reassembler()
        self.assertIsNone(reasm.push(decode_frame(tx.frames[0]), 0))
        reasm.tick(10000)  # протухание (> 5000 мс)
        self.assertEqual(reasm.dropped, 1)
        # Начало заново: старые части не мешают.
        self.assertIsNone(reasm.push(decode_frame(tx.frames[0]), 10000))
        self.assertIsNone(reasm.push(decode_frame(tx.frames[1]), 10000))
        msg = reasm.push(decode_frame(tx.frames[2]), 10000)
        self.assertIsNotNone(msg)

    def test_router_integration(self):
        # Битый фрагмент отсекается роутером (stats.frag_dropped).
        tx = TxLog()
        b = Router(NetConfig(node_id=6), tx)
        bad = Frame(src=5, dst=6, ttl=8, type=MsgType.MISSION, seq=77,
                    payload=bytes([MsgType.MISSION, 9, 3]))
        bad.is_fragment = True
        self.assertEqual(b.on_frame(encode_frame(bad)), [])
        self.assertEqual(b.stats.frag_dropped, 1)


if __name__ == "__main__":
    unittest.main()
