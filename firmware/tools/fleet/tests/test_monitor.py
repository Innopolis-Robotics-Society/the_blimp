"""Тесты статистики монитора (monitor)."""

import _ctx  # noqa: F401
import unittest

import crsf
import mavframes
import monitor


def crsf_frame(frame_type, payload):
    body = bytes([frame_type]) + payload
    return bytes([0xC8, len(body) + 1]) + body + bytes([crsf.crc8(body)])


class TestMonitorStats(unittest.TestCase):
    def test_counts_mavlink_and_crsf(self):
        stats = monitor.MonitorStats()
        stream = (mavframes.build_frame_v2(0, bytes(9)) +
                  mavframes.build_frame_v2(30, bytes(9)) +
                  mavframes.build_frame_v2(30, bytes(9)) +
                  crsf_frame(0x16, bytes(22)) +
                  b"\x00garbage\xff")
        stats.feed(stream)
        self.assertEqual(stats.bytes_total, len(stream))
        self.assertEqual(stats.mav_frames[0], 1)
        self.assertEqual(stats.mav_frames[30], 2)
        self.assertEqual(stats.crsf_frames[0x16], 1)

    def test_link_stats_captured(self):
        payload = bytes([90, 88, 97, 0xF6, 0, 2, 3, 70, 95, 8])
        stats = monitor.MonitorStats()
        stats.feed(crsf_frame(0x14, payload))
        self.assertIsNotNone(stats.link_stats)
        self.assertEqual(stats.link_stats.uplink_lq, 97)
        self.assertIn("LQ 97%", stats.counts_line())
        self.assertIn("RSSI -90/-88 dBm", stats.counts_line())

    def test_probe_frames_show_up_as_heartbeat(self):
        stats = monitor.MonitorStats()
        stats.feed(mavframes.build_probe_frame(1, 100))
        self.assertEqual(stats.mav_frames[0], 1)

    def test_snapshot_and_summary(self):
        stats = monitor.MonitorStats()
        stats.feed(mavframes.build_frame_v2(0, bytes(9)))
        line = stats.snapshot_line()
        self.assertIn("байт", line)
        self.assertIn("HEARTBEAT", line)
        summary = stats.summary()
        self.assertIn("итог", summary)

    def test_empty_stream(self):
        stats = monitor.MonitorStats()
        self.assertEqual(stats.counts_line(), "кадров нет")

    def test_split_frames_across_reads(self):
        stats = monitor.MonitorStats()
        raw = mavframes.build_frame_v2(77, bytes(3))
        for i in range(0, len(raw), 4):
            stats.feed(raw[i:i + 4])
        self.assertEqual(stats.mav_frames[77], 1)

    def test_msg_name_via_pymavlink(self):
        # если pymavlink есть — имена берутся из диалекта
        self.assertEqual(monitor.msg_name(0), "HEARTBEAT")
        self.assertEqual(monitor.msg_name(9999), "#9999")


if __name__ == "__main__":
    unittest.main()
