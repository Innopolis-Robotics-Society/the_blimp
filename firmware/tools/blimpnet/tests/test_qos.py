"""Тесты QoS blimpnet v1: классы трафика, приоритетная очередь, дропы.
Сценарии 1:1 с tests/test_net_qos.cpp.
"""

import unittest

from tools.blimpnet.codec import MsgType, TrafficClass, class_of_type
from tools.blimpnet.qos import CAPACITY, TxQueue, class_of_frame


class TestClasses(unittest.TestCase):
    def test_class_of_type(self):
        self.assertEqual(class_of_type(MsgType.ACK), TrafficClass.CRITICAL)
        self.assertEqual(class_of_type(MsgType.COMMAND), TrafficClass.COMMAND)
        self.assertEqual(class_of_type(MsgType.RPC_REQUEST),
                         TrafficClass.COMMAND)
        self.assertEqual(class_of_type(MsgType.TELEMETRY),
                         TrafficClass.TELEMETRY)
        self.assertEqual(class_of_type(MsgType.FILE_CHUNK), TrafficClass.BULK)
        self.assertEqual(class_of_type(MsgType.LOG), TrafficClass.BULK)

    def test_class_of_frame(self):
        # v0-кадр: класс из типа; v1: из битов [3..2].
        v0 = bytes([0xAA, 0x00]) + bytes(5) + bytes([MsgType.ACK]) + bytes(4)
        self.assertEqual(class_of_frame(v0), TrafficClass.CRITICAL)
        v1 = bytes([0xAA, 0x48]) + bytes(11)  # v1 + class COMMAND (0x8)
        self.assertEqual(class_of_frame(v1), TrafficClass.COMMAND)


class TestTxQueue(unittest.TestCase):
    def test_priority_order(self):
        q = TxQueue()
        self.assertTrue(q.push(TrafficClass.BULK, b"b1"))
        self.assertTrue(q.push(TrafficClass.TELEMETRY, b"t1"))
        self.assertTrue(q.push(TrafficClass.COMMAND, b"c1"))
        self.assertTrue(q.push(TrafficClass.BULK, b"b2"))
        self.assertTrue(q.push(TrafficClass.CRITICAL, b"k1"))
        self.assertTrue(q.push(TrafficClass.COMMAND, b"c2"))
        self.assertEqual(q.size(), 6)

        order = []
        while True:
            item = q.pop()
            if item is None:
                break
            order.append(item[1])
        self.assertEqual(order, [b"k1", b"c1", b"c2", b"t1", b"b1", b"b2"])

    def test_overload_drops_bulk_first(self):
        q = TxQueue()
        for cls, marker in [(TrafficClass.BULK, b"1"), (TrafficClass.BULK, b"2"),
                            (TrafficClass.TELEMETRY, b"3"),
                            (TrafficClass.TELEMETRY, b"4"),
                            (TrafficClass.COMMAND, b"5"),
                            (TrafficClass.COMMAND, b"6"),
                            (TrafficClass.CRITICAL, b"7"),
                            (TrafficClass.CRITICAL, b"8")]:
            self.assertTrue(q.push(cls, marker))
        self.assertEqual(q.size(), CAPACITY)

        # Critical при полном пуле вытесняет самый старый Bulk.
        self.assertTrue(q.push(TrafficClass.CRITICAL, b"9"))
        self.assertEqual(q.dropped(), 1)
        self.assertEqual(q.dropped(TrafficClass.BULK), 1)
        self.assertEqual(q.size(TrafficClass.BULK), 1)
        self.assertEqual(q.size(TrafficClass.CRITICAL), 3)

        # Bulk при полном пуле: вытеснять некого — дропается входящий.
        self.assertFalse(q.push(TrafficClass.BULK, b"a"))
        self.assertEqual(q.dropped(), 2)

        # Telemetry вытесняет оставшийся Bulk.
        self.assertTrue(q.push(TrafficClass.TELEMETRY, b"t"))
        self.assertEqual(q.size(TrafficClass.BULK), 0)
        self.assertEqual(q.size(TrafficClass.TELEMETRY), 3)

    def test_restore_keeps_order(self):
        q = TxQueue()
        q.push(TrafficClass.COMMAND, b"c1")
        q.push(TrafficClass.COMMAND, b"c2")
        cls, frame = q.pop()
        self.assertEqual(frame, b"c1")
        self.assertTrue(q.restore(cls, frame))
        self.assertEqual(q.size(TrafficClass.COMMAND), 2)
        self.assertEqual(q.pop()[1], b"c1")  # порядок сохранён
        self.assertEqual(q.pop()[1], b"c2")


if __name__ == "__main__":
    unittest.main()
