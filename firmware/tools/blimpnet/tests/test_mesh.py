"""Тесты сети blimpnet: A(1) — B(2) — C(3) через in-memory эфиры.

Сценарии 1:1 с tests/test_net_mesh.cpp: multi-hop, потери+повторы,
фрагментация через реле, broadcast.
"""

import unittest

from tools.blimpnet.codec import NODE_BROADCAST, MsgType
from tools.blimpnet.memnet import Fanout, Medium, Port
from tools.blimpnet.router import NetConfig, Router


class Collector:
    def __init__(self, router: Router) -> None:
        self.router = router
        self.messages = []

    def on_frame(self, frame: bytes) -> None:
        self.messages.extend(self.router.on_frame(frame))


class Mesh:
    """Топология: m1 = {A, B}, m2 = {B, C}. У B два интерфейса."""

    def __init__(self) -> None:
        self.m1, self.m2 = Medium(), Medium()

        def make(medium: Medium, node_id: int):
            fan = Fanout()
            port = Port(medium)
            fan.add(port)
            router = Router(NetConfig(node_id=node_id), fan)
            collector = Collector(router)
            port.bind(collector)
            return router, collector, fan

        self.a_router, self.a_rx, _ = make(self.m1, 1)
        self.b_router, self.b_rx, b_fan = make(self.m1, 2)
        self.c_router, self.c_rx, _ = make(self.m2, 3)
        b2 = Port(self.m2)
        b2.bind(self.b_rx)
        b_fan.add(b2)

    def pump_all(self) -> None:
        for _ in range(64):
            if self.m1.pump() + self.m2.pump() == 0:
                return


def pattern(length: int) -> bytes:
    return bytes((i * 11 + 5) & 0xFF for i in range(length))


class TestMesh(unittest.TestCase):
    def setUp(self):
        self.net = Mesh()

    def test_multihop_unicast_with_ack(self):
        seq = self.net.a_router.send(3, MsgType.COMMAND, b"\xc0\xff\xee\x01",
                                    need_ack=True)
        self.net.pump_all()

        self.assertEqual(len(self.net.c_rx.messages), 1)
        msg = self.net.c_rx.messages[0]
        self.assertEqual(msg.src, 1)
        self.assertEqual(msg.type, MsgType.COMMAND)
        self.assertEqual(msg.seq, seq)
        self.assertEqual(self.net.a_router.pending_count(), 0)
        self.assertEqual(self.net.a_router.stats.acked, 1)
        # B — реле: данные + ACK.
        self.assertEqual(len(self.net.b_rx.messages), 0)
        self.assertEqual(self.net.b_router.stats.forwarded, 2)
        self.assertEqual(self.net.c_router.stats.ack_sent, 1)

    def test_multihop_retry_recovers_lost_second_hop(self):
        self.net.m2.drop_next(1)  # B->C потерял первую копию
        seq = self.net.a_router.send(3, MsgType.COMMAND, b"\x01\x02\x03",
                                    need_ack=True)
        self.net.pump_all()
        self.assertEqual(len(self.net.c_rx.messages), 0)
        self.assertEqual(self.net.a_router.pending_count(), 1)

        self.net.a_router.tick(500)  # повтор пройдёт через дедуп-реле
        self.net.pump_all()
        self.assertEqual(len(self.net.c_rx.messages), 1)
        self.assertEqual(self.net.c_rx.messages[0].seq, seq)
        self.assertEqual(self.net.a_router.pending_count(), 0)
        self.assertEqual(self.net.a_router.stats.retransmits, 1)
        self.assertEqual(self.net.b_router.stats.dup_dropped, 1)

    def test_multihop_fragmented_message(self):
        data = pattern(700)
        self.net.a_router.send_long(3, MsgType.MISSION, data, need_ack=True)
        self.net.pump_all()

        self.assertEqual(len(self.net.c_rx.messages), 1)
        msg = self.net.c_rx.messages[0]
        self.assertTrue(msg.was_fragmented)
        self.assertEqual(msg.data, data)
        self.assertEqual(self.net.a_router.pending_count(), 0)
        self.assertEqual(self.net.a_router.stats.acked, 3)
        self.assertEqual(self.net.c_router.stats.frag_reassembled, 1)

    def test_multihop_fragment_retry_with_loss(self):
        data = pattern(500)
        self.net.m2.drop_next(1)
        self.net.a_router.send_long(3, MsgType.FILE_CHUNK, data, need_ack=True)
        self.net.pump_all()
        self.assertEqual(len(self.net.c_rx.messages), 0)  # не собралось

        self.net.a_router.tick(500)
        self.net.pump_all()
        self.assertEqual(len(self.net.c_rx.messages), 1)
        self.assertTrue(self.net.c_rx.messages[0].was_fragmented)
        self.assertEqual(self.net.c_rx.messages[0].data, data)
        self.assertEqual(self.net.a_router.pending_count(), 0)

    def test_multihop_broadcast(self):
        self.net.a_router.send(NODE_BROADCAST, MsgType.TELEMETRY, b"\x55\xaa")
        self.net.pump_all()
        self.assertEqual(len(self.net.a_rx.messages), 0)
        self.assertEqual(len(self.net.b_rx.messages), 1)
        self.assertEqual(len(self.net.c_rx.messages), 1)
        self.assertEqual(self.net.c_rx.messages[0].src, 1)
        self.assertGreaterEqual(self.net.b_router.stats.dup_dropped, 1)

    def test_multihop_hello_and_ping(self):
        self.net.a_router.send_hello(1, 1)
        self.net.pump_all()
        neighbors = self.net.c_router.neighbors()
        self.assertEqual(len(neighbors), 1)
        self.assertEqual(neighbors[0].node_id, 1)
        self.assertEqual(neighbors[0].hops, 1)

        self.net.a_router.send(3, MsgType.PING, b"\x00\x01", need_ack=True)
        self.net.pump_all()
        self.assertEqual(len(self.net.c_rx.messages), 1)
        self.assertEqual(self.net.c_rx.messages[0].type, MsgType.PING)
        self.assertEqual(self.net.a_router.pending_count(), 0)


if __name__ == "__main__":
    unittest.main()
