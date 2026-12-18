"""Тесты blimpnet v1: версионирование кадров, v1-раскладка (next_hop),
классы QoS в ver/flags, совместимость v0/v1 в одном потоке, next-hop
логика роутера. Сценарии 1:1 с tests/test_net_v1.cpp.
"""

import unittest

from tools.blimpnet.codec import (
    CLASS_MASK,
    CRC_LEN,
    FLAG_CLASS_SHIFT,
    HEADER_LEN_V1,
    MAX_FRAME_LEN,
    MAX_PAYLOAD,
    PROTO_VERSION_0,
    PROTO_VERSION_1,
    Frame,
    MsgType,
    StreamParser,
    TrafficClass,
    class_of_type,
    decode_frame,
    encode_frame,
)
from tools.blimpnet.memnet import Fanout, Medium, Port
from tools.blimpnet.router import NetConfig, Router


class Collector:
    def __init__(self, router: Router) -> None:
        self.router = router
        self.messages = []

    def on_frame(self, frame: bytes) -> None:
        self.messages.extend(self.router.on_frame(frame))


class Node:
    """Узел v1: роутер + порт(ы) в эфире + сбор доставленных сообщений."""

    def __init__(self, medium: Medium, node_id: int,
                 version: int = PROTO_VERSION_1) -> None:
        self.fan = Fanout()
        self.port = Port(medium)
        self.fan.add(self.port)
        self.router = Router(NetConfig(node_id=node_id, proto_version=version),
                             self.fan)
        self.collector = Collector(self.router)
        self.port.bind(self.collector)

    @property
    def messages(self):
        return self.collector.messages


def pump_all(*mediums: Medium) -> None:
    for _ in range(64):
        if sum(m.pump() for m in mediums) == 0:
            return


class TestV1Frame(unittest.TestCase):
    def test_v1_roundtrip(self):
        f = Frame(ver_flags=0, src=0x0001, dst=0x0003, next_hop=0x0002,
                  ttl=6, type=MsgType.COMMAND, seq=0x0007,
                  payload=bytes([1, 2, 3]))
        f.version = PROTO_VERSION_1
        f.need_ack = True
        f.traffic_class = TrafficClass.COMMAND
        raw = encode_frame(f)
        self.assertEqual(len(raw), HEADER_LEN_V1 + 3 + CRC_LEN)
        self.assertEqual(raw[6], 0x02)  # next_hop LE
        self.assertEqual(raw[7], 0x00)

        g = decode_frame(raw)
        self.assertIsNotNone(g)
        self.assertEqual(g.version, PROTO_VERSION_1)
        self.assertEqual(g.next_hop, 0x0002)
        self.assertEqual(g.ttl, 6)
        self.assertTrue(g.need_ack)
        self.assertEqual(g.traffic_class, TrafficClass.COMMAND)
        self.assertEqual(g.payload, bytes([1, 2, 3]))

    def test_v1_class_bits_wire(self):
        f = Frame(type=MsgType.ACK)
        f.version = PROTO_VERSION_1
        f.traffic_class = TrafficClass.CRITICAL
        raw = encode_frame(f)
        self.assertEqual((raw[1] & CLASS_MASK) >> FLAG_CLASS_SHIFT,
                         int(TrafficClass.CRITICAL))
        # У v0-кадра класс выводится из типа.
        self.assertEqual(Frame(type=MsgType.ACK).traffic_class,
                         TrafficClass.CRITICAL)
        self.assertEqual(Frame(type=MsgType.FILE_CHUNK).traffic_class,
                         TrafficClass.BULK)

    def test_v1_max_payload(self):
        f = Frame(src=1, dst=2, ttl=4, type=MsgType.LOG, seq=9,
                  payload=bytes(MAX_PAYLOAD))
        f.version = PROTO_VERSION_1
        raw = encode_frame(f)
        self.assertEqual(len(raw), MAX_FRAME_LEN)  # 13 + 240 + 2 = 255
        self.assertEqual(decode_frame(raw).len, MAX_PAYLOAD)

    def test_encode_rejects_reserved_version(self):
        f = Frame(payload=b"\x01")
        f.version = 2
        with self.assertRaises(ValueError):
            encode_frame(f)

    def test_v0_v1_share_one_stream(self):
        v0 = Frame(src=1, dst=2, ttl=3, type=MsgType.TELEMETRY, seq=10,
                   payload=b"\xde\xad")
        v1 = Frame(src=2, dst=1, next_hop=1, ttl=3, type=MsgType.COMMAND,
                   seq=11, payload=b"\xbe")
        v1.version = PROTO_VERSION_1

        parser = StreamParser()
        frames = parser.feed(encode_frame(v0) + encode_frame(v1))
        self.assertEqual([fr.version for fr in frames],
                         [PROTO_VERSION_0, PROTO_VERSION_1])
        self.assertEqual(frames[1].next_hop, 1)
        self.assertEqual(parser.stats.version_errors, 0)

    def test_class_of_type(self):
        self.assertEqual(class_of_type(MsgType.ACK), TrafficClass.CRITICAL)
        self.assertEqual(class_of_type(MsgType.COMMAND), TrafficClass.COMMAND)
        self.assertEqual(class_of_type(MsgType.TIME_SYNC_REQ),
                         TrafficClass.COMMAND)
        self.assertEqual(class_of_type(MsgType.TELEMETRY),
                         TrafficClass.TELEMETRY)
        self.assertEqual(class_of_type(MsgType.FILE_CHUNK), TrafficClass.BULK)


class Mesh:
    """Топология A(1) — B(2) — C(3): m1 = {A, B}, m2 = {B, C}, у B два
    интерфейса (как в tests/test_net_mesh.cpp)."""

    def __init__(self) -> None:
        self.m1, self.m2 = Medium(), Medium()
        self.a = Node(self.m1, 1)
        self.b = Node(self.m1, 2)
        self.c = Node(self.m2, 3)
        self.b2 = Port(self.m2)
        self.b2.bind(self.b.collector)
        self.b.fan.add(self.b2)

    def pump_all(self) -> None:
        for _ in range(64):
            if self.m1.pump() + self.m2.pump() == 0:
                return


class TestRouterV1(unittest.TestCase):
    """next-hop семантика роутера: 1:1 с tests/test_net_v1.cpp."""

    def test_send_sets_next_hop(self):
        net = Mesh()
        for _ in range(2):  # два круга HELLO: B рекламирует маршрут к C
            net.a.router.send_hello(0, 0)
            net.b.router.send_hello(0, 0)
            net.c.router.send_hello(0, 0)
            net.pump_all()

        route = net.a.router.routes.next_hop(3)
        self.assertEqual(route, (2, 2))  # next-hop B, cost 2
        net.a.router.send(3, MsgType.TELEMETRY)
        net.pump_all()
        self.assertEqual(len(net.c.messages), 1)
        self.assertEqual(net.c.messages[0].version, PROTO_VERSION_1)

    def test_flood_fallback_without_route(self):
        net = Mesh()
        net.a.router.send(3, MsgType.TELEMETRY)
        net.pump_all()
        self.assertEqual(len(net.c.messages), 1)  # дошло через B по flood

    def test_relay_only_when_addressed(self):
        m = Medium()
        Node(m, 1)
        b = Node(m, 2)
        Node(m, 3)

        f = Frame(src=1, dst=3, next_hop=3, ttl=8, type=MsgType.TELEMETRY,
                  seq=1)
        f.version = PROTO_VERSION_1
        b.router.on_frame(encode_frame(f))
        self.assertEqual(b.router.stats.nh_dropped, 1)
        self.assertEqual(b.router.stats.forwarded, 0)

        f.next_hop = 2
        f.seq = 2
        b.router.on_frame(encode_frame(f))
        self.assertEqual(b.router.stats.forwarded, 1)


if __name__ == "__main__":
    unittest.main()
