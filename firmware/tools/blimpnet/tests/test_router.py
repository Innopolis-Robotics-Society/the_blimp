"""Тесты роутера blimpnet: flood+дедуп, TTL, HELLO-соседи, ACK/повторы.

Сценарии 1:1 с tests/test_net_router.cpp и tests/test_net_ack.cpp.
"""

import unittest

from tools.blimpnet.codec import (
    MAX_PAYLOAD,
    NODE_BROADCAST,
    SEQ_INVALID,
    Frame,
    MsgType,
    encode_frame,
)
from tools.blimpnet.memnet import Fanout, Medium, Port
from tools.blimpnet.router import MAX_PENDING, NetConfig, Router


class Collector:
    """Прослушка доставок роутера (Port.bind принимает любой on_frame)."""

    def __init__(self, router: Router) -> None:
        self.router = router
        self.messages = []

    def on_frame(self, frame: bytes) -> None:
        self.messages.extend(self.router.on_frame(frame))


class Node:
    """Узел: роутер + порт в эфире + сбор доставленных сообщений."""

    def __init__(self, medium: Medium, node_id: int) -> None:
        self.fan = Fanout()
        self.port = Port(medium)
        self.fan.add(self.port)
        self.router = Router(NetConfig(node_id=node_id), self.fan)
        self.collector = Collector(self.router)
        self.port.bind(self.collector)

    @property
    def messages(self):
        return self.collector.messages


def pump_all(*mediums: Medium) -> None:
    for _ in range(64):
        if sum(m.pump() for m in mediums) == 0:
            return


def raw_frame(src, dst, ttl, msg_type, seq, payload=b"") -> bytes:
    return encode_frame(Frame(src=src, dst=dst, ttl=ttl, type=msg_type,
                              seq=seq, payload=bytes(payload)))


class TestFloodAndDedup(unittest.TestCase):
    def setUp(self):
        self.m1, self.m2 = Medium(), Medium()
        self.a = Node(self.m1, 1)
        self.b = Node(self.m1, 2)
        self.c = Node(self.m2, 3)
        self.b.fan.add(Port(self.m2))
        self.b.fan.ports[-1].bind(self.b.collector)

    def test_flood_forwards_unicast(self):
        seq = self.a.router.send(3, MsgType.COMMAND, b"\x01\x02\x03", need_ack=True)
        self.assertNotEqual(seq, SEQ_INVALID)
        pump_all(self.m1, self.m2)

        self.assertEqual(len(self.c.messages), 1)
        msg = self.c.messages[0]
        self.assertEqual(msg.src, 1)
        self.assertEqual(msg.dst, 3)
        self.assertEqual(msg.type, MsgType.COMMAND)
        self.assertEqual(msg.seq, seq)
        self.assertEqual(msg.data, b"\x01\x02\x03")
        self.assertEqual(len(self.b.messages), 0)
        # B — реле: форвардит данные и ACK (need_ack).
        self.assertEqual(self.b.router.stats.forwarded, 2)
        self.assertEqual(self.a.router.stats.acked, 1)

    def test_dedup_no_double_delivery(self):
        raw = raw_frame(1, 3, 8, MsgType.LOG, 42, b"\xaa\x55")
        self.a.port.send_frame(raw)
        pump_all(self.m1, self.m2)
        self.assertEqual(len(self.c.messages), 1)

        self.a.port.send_frame(raw)  # копия (src, seq)
        pump_all(self.m1, self.m2)
        self.assertEqual(len(self.c.messages), 1)
        self.assertEqual(self.b.router.stats.dup_dropped, 1)
        self.assertEqual(self.b.router.stats.forwarded, 1)

        # Другой seq — обычный кадр.
        self.a.port.send_frame(raw_frame(1, 3, 8, MsgType.LOG, 43, b"\xaa\x55"))
        pump_all(self.m1, self.m2)
        self.assertEqual(len(self.c.messages), 2)

    def test_ttl_limits_hops(self):
        self.a.port.send_frame(raw_frame(1, 3, 1, MsgType.LOG, 1, b"\x07"))
        pump_all(self.m1, self.m2)
        self.assertEqual(len(self.c.messages), 0)
        self.assertEqual(self.b.router.stats.ttl_dropped, 1)

        self.a.port.send_frame(raw_frame(1, 3, 0, MsgType.LOG, 2, b"\x07"))
        pump_all(self.m1, self.m2)
        self.assertEqual(self.b.router.stats.ttl_dropped, 2)

    def test_delivers_to_self_without_forward(self):
        self.a.router.send(2, MsgType.COMMAND, b"\x09\x08\x07\x06")
        pump_all(self.m1, self.m2)
        self.assertEqual(len(self.b.messages), 1)
        self.assertEqual(self.b.router.stats.forwarded, 0)
        self.assertEqual(len(self.c.messages), 0)

    def test_broadcast_delivers_and_forwards(self):
        self.a.router.send(NODE_BROADCAST, MsgType.TELEMETRY, b"\x11\x22")
        pump_all(self.m1, self.m2)
        self.assertEqual(len(self.a.messages), 0)
        self.assertEqual(len(self.b.messages), 1)
        self.assertEqual(len(self.c.messages), 1)
        # Копия от C вернулась в B — дедуп отсёк.
        self.assertEqual(self.b.router.stats.dup_dropped, 1)

    def test_hello_neighbors(self):
        self.a.router.send_hello(3, 7)
        pump_all(self.m1, self.m2)

        neighbors = self.b.router.neighbors()
        self.assertEqual(len(neighbors), 1)
        self.assertEqual(neighbors[0].node_id, 1)
        self.assertEqual(neighbors[0].role, 3)
        self.assertEqual(neighbors[0].app_ver, 7)
        self.assertEqual(neighbors[0].hops, 0)

        # C видит A через B (hops == 1); HELLO приложению не доставляется.
        neighbors = self.c.router.neighbors()
        self.assertEqual(len(neighbors), 1)
        self.assertEqual(neighbors[0].hops, 1)
        self.assertEqual(len(self.c.messages), 0)

    def test_own_frames_dropped(self):
        raw = raw_frame(1, 2, 8, MsgType.LOG, 5, b"\x05")
        self.assertEqual(self.a.router.on_frame(raw), [])
        self.assertEqual(self.a.router.stats.own_dropped, 1)

    def test_send_rejects_oversize(self):
        self.assertEqual(self.a.router.send(2, MsgType.LOG, b"\x00" * (MAX_PAYLOAD + 1)),
                         SEQ_INVALID)


class TestAckAndRetry(unittest.TestCase):
    def setUp(self):
        self.m = Medium()
        self.a = Node(self.m, 1)
        self.b = Node(self.m, 2)

    def test_ack_closes_pending(self):
        seq = self.a.router.send(2, MsgType.COMMAND, b"\x01\x02\x03", need_ack=True)
        self.assertNotEqual(seq, SEQ_INVALID)
        self.assertEqual(self.a.router.pending_count(), 1)
        pump_all(self.m)

        self.assertEqual(len(self.b.messages), 1)
        self.assertEqual(self.b.router.stats.ack_sent, 1)
        self.assertEqual(self.a.router.pending_count(), 0)
        self.assertEqual(self.a.router.stats.acked, 1)
        self.assertEqual(self.a.router.stats.retransmits, 0)

    def test_retry_after_lost_frame(self):
        self.m.drop_next(1)
        seq = self.a.router.send(2, MsgType.COMMAND, b"\xde\xad", need_ack=True)
        pump_all(self.m)
        self.assertEqual(len(self.b.messages), 0)
        self.assertEqual(self.a.router.pending_count(), 1)

        self.a.router.tick(499)  # до таймаута — тишина
        pump_all(self.m)
        self.assertEqual(self.a.router.stats.retransmits, 0)

        self.a.router.tick(500)  # повтор
        pump_all(self.m)
        self.assertEqual(len(self.b.messages), 1)
        self.assertEqual(self.b.messages[0].seq, seq)
        self.assertEqual(self.a.router.stats.retransmits, 1)
        self.assertEqual(self.a.router.pending_count(), 0)

    def test_lost_ack_triggers_dup_reack(self):
        self.a.router.send(2, MsgType.COMMAND, b"\x42", need_ack=True)
        self.m.drop_next(1)  # ACK от B потерян
        pump_all(self.m)
        self.assertEqual(len(self.b.messages), 1)
        self.assertEqual(self.a.router.pending_count(), 1)

        self.a.router.tick(500)  # повтор данных -> дубликат -> пере-ACK
        pump_all(self.m)
        self.assertEqual(len(self.b.messages), 1)  # дубликат не доставлен
        self.assertEqual(self.b.router.stats.ack_sent, 2)
        self.assertEqual(self.a.router.pending_count(), 0)

    def test_exhaustion_after_max_attempts(self):
        self.m.drop_next(3)
        self.a.router.send(2, MsgType.COMMAND, b"\x01", need_ack=True)

        pump_all(self.m)
        self.a.router.tick(500)
        pump_all(self.m)
        self.a.router.tick(1000)
        pump_all(self.m)
        self.assertEqual(self.a.router.pending_count(), 1)
        self.a.router.tick(1500)  # попытки исчерпаны

        self.assertEqual(self.a.router.pending_count(), 0)
        self.assertEqual(self.a.router.stats.retransmits, 2)
        self.assertEqual(self.a.router.stats.send_failed, 1)
        self.assertEqual(len(self.b.messages), 0)

    def test_no_retry_without_need_ack(self):
        self.m.drop_next(1)
        self.a.router.send(2, MsgType.TELEMETRY, b"\x01")
        self.assertEqual(self.a.router.pending_count(), 0)
        self.a.router.tick(5000)
        pump_all(self.m)
        self.assertEqual(self.a.router.stats.retransmits, 0)

    def test_wrong_ack_does_not_close(self):
        seq = self.a.router.send(2, MsgType.COMMAND, b"\x01", need_ack=True)
        ack = raw_frame(9, 1, 8, MsgType.ACK, seq)  # от чужого узла
        self.assertEqual(self.a.router.on_frame(ack), [])
        self.assertEqual(self.a.router.pending_count(), 1)
        pump_all(self.m)  # настоящий ACK от B
        self.assertEqual(self.a.router.pending_count(), 0)

    def test_pending_limit(self):
        for _ in range(MAX_PENDING):
            self.assertNotEqual(
                self.a.router.send(2, MsgType.COMMAND, b"\x01", need_ack=True),
                SEQ_INVALID)
        self.assertEqual(
            self.a.router.send(2, MsgType.COMMAND, b"\x01", need_ack=True), SEQ_INVALID)
        self.assertEqual(self.a.router.stats.send_failed, 1)

    def test_broadcast_ignores_need_ack(self):
        seq = self.a.router.send(NODE_BROADCAST, MsgType.COMMAND, b"\x01", need_ack=True)
        self.assertNotEqual(seq, SEQ_INVALID)
        self.assertEqual(self.a.router.pending_count(), 0)
        pump_all(self.m)
        self.assertEqual(len(self.b.messages), 1)
        self.assertEqual(self.b.router.stats.ack_sent, 0)


if __name__ == "__main__":
    unittest.main()
