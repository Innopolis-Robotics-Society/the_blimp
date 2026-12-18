"""Тесты теста эфира (linktest) на фейковых парах serial-портов."""

import _ctx  # noqa: F401
import unittest

import linktest
import mavframes


class FakePort:
    """Минимальная пара «провод»: write одного попадает в read другого.

    drop_all у ПРИЁМНИКА означает «эфир в эту сторону молчит».
    """

    def __init__(self, name="fake", drop_all=False):
        self.name = name
        self.rx = bytearray()
        self.peer = None
        self.drop_all = drop_all

    def write(self, data):
        if self.peer is not None and not self.peer.drop_all:
            self.peer.rx.extend(data)

    def read(self, n):
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def reset_input_buffer(self):
        self.rx.clear()


def make_pair():
    a, b = FakePort("A"), FakePort("B")
    a.peer, b.peer = b, a
    return a, b


class TestLinkTest(unittest.TestCase):
    def test_pass_both_directions(self):
        a, b = make_pair()
        report = linktest.run_link_test(a, b, frames=5, gap_s=0.0, drain_s=0.2)
        self.assertTrue(report.passed)
        self.assertEqual(report.a2b.sent, 5)
        self.assertEqual(report.a2b.received, 5)
        self.assertEqual(report.b2a.received, 5)
        self.assertEqual(report.a2b.lost, 0)
        self.assertGreaterEqual(report.a2b.min_ms, 0.0)

    def test_total_loss_fails(self):
        a, b = make_pair()
        b.drop_all = True  # A->B всё теряется
        report = linktest.run_link_test(a, b, frames=3, gap_s=0.0, drain_s=0.1,
                                       min_delivery=0.5)
        self.assertFalse(report.passed)
        self.assertEqual(report.a2b.received, 0)
        self.assertIn("FAIL", report.format())

    def test_loss_below_threshold_fails(self):
        a, b = make_pair()
        orig_write = a.write
        count = {"n": 0}

        def lossy_write(data):
            count["n"] += 1
            if count["n"] % 2 == 0:  # каждый второй кадр теряется
                return
            orig_write(data)

        a.write = lossy_write
        report = linktest.run_link_test(a, b, frames=4, gap_s=0.0, drain_s=0.1,
                                       min_delivery=0.9)
        self.assertEqual(report.a2b.received, 2)
        self.assertEqual(report.a2b.delivery, 0.5)
        self.assertFalse(report.passed)

    def test_latency_threshold(self):
        a, b = make_pair()
        report = linktest.run_link_test(a, b, frames=2, gap_s=0.0, drain_s=0.1,
                                       max_latency_ms=-1.0)  # любой латент > -1
        self.assertFalse(report.passed)

    def test_duplicates_not_counted_twice(self):
        a, b = make_pair()
        orig_write = a.write

        def dup_write(data):
            orig_write(data)
            orig_write(data)

        a.write = dup_write
        report = linktest.run_link_test(a, b, frames=3, gap_s=0.0, drain_s=0.1)
        self.assertEqual(report.a2b.received, 3)

    def test_probe_frames_are_real_mavlink(self):
        """Кадры теста валидны для прошивки (crc сходится, формат канонический)."""
        raw = mavframes.build_probe_frame(0, 42)
        frames = mavframes.MavlinkParser().feed(raw)
        self.assertEqual(len(frames), 1)
        self.assertTrue(frames[0].crc_ok)
        self.assertEqual(mavframes.match_probe(frames[0]), (0, 42))

    def test_format_contains_verdict(self):
        a, b = make_pair()
        report = linktest.run_link_test(a, b, frames=2, gap_s=0.0, drain_s=0.1)
        text = report.format()
        self.assertIn("A->B", text)
        self.assertIn("B->A", text)
        self.assertIn("PASS", text)


if __name__ == "__main__":
    unittest.main()
