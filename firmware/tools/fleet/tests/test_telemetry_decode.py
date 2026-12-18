"""Тесты декодирования телеметрии MAVLink (mavframes.decode_telemetry)
и снимка статистики монитора для веб-интерфейса (MonitorStats.to_dict)."""

import _ctx  # noqa: F401
import struct
import unittest

import mavframes
import monitor


def frame(msgid: int, payload: bytes):
    raw = mavframes.build_frame_v2(msgid, payload)
    return mavframes.MavlinkParser().feed(raw)[0]


class TestDecodeTelemetry(unittest.TestCase):
    def test_heartbeat(self):
        f = frame(0, struct.pack("<IBBBBB", 0x1234, 1, 3, 0x80, 4, 3))
        tel = mavframes.decode_telemetry(f)
        self.assertEqual(tel["name"], "HEARTBEAT")
        self.assertEqual(tel["values"]["custom_mode"], 0x1234)
        self.assertEqual(tel["values"]["type"], 1)
        self.assertEqual(tel["values"]["mavlink_version"], 3)

    def test_local_position_ned(self):
        f = frame(32, struct.pack("<Iffffff", 1000, 1.5, -2.25, -3.0, 0.1, 0.2, -0.5))
        tel = mavframes.decode_telemetry(f)
        self.assertEqual(tel["name"], "LOCAL_POSITION_NED")
        self.assertAlmostEqual(tel["values"]["x"], 1.5)
        self.assertAlmostEqual(tel["values"]["z"], -3.0)
        self.assertAlmostEqual(tel["values"]["vz"], -0.5)

    def test_attitude(self):
        f = frame(30, struct.pack("<Iffffff", 7, 0.1, -0.2, 1.57, 0.0, 0.0, 0.01))
        tel = mavframes.decode_telemetry(f)
        self.assertEqual(tel["name"], "ATTITUDE")
        self.assertAlmostEqual(tel["values"]["yaw"], 1.57, places=5)

    def test_global_position_int(self):
        f = frame(33, struct.pack("<IiiiihhhH", 5, 557500000, 376100000,
                                  150000, 12000, 15, -20, 5, 900))
        tel = mavframes.decode_telemetry(f)
        self.assertEqual(tel["name"], "GLOBAL_POSITION_INT")
        self.assertEqual(tel["values"]["lat"], 557500000)
        self.assertEqual(tel["values"]["relative_alt"], 12000)
        self.assertEqual(tel["values"]["hdg"], 900)

    def test_vfr_hud(self):
        f = frame(74, struct.pack("<ffffhH", 12.5, 11.0, 30.2, 0.4, 270, 55))
        tel = mavframes.decode_telemetry(f)
        self.assertEqual(tel["name"], "VFR_HUD")
        self.assertAlmostEqual(tel["values"]["airspeed"], 12.5)
        self.assertEqual(tel["values"]["heading"], 270)
        self.assertEqual(tel["values"]["throttle"], 55)

    def test_unknown_msgid_is_none(self):
        self.assertIsNone(mavframes.decode_telemetry(frame(77, bytes(3))))
        self.assertIsNone(mavframes.decode_telemetry(frame(253, bytes(50))))

    def test_short_payload_is_none(self):
        self.assertIsNone(mavframes.decode_telemetry(frame(32, bytes(9))))

    def test_longer_payload_is_ok(self):
        # расширенный payload (нулевые байты в конце) декодируется по префиксу
        f = frame(0, struct.pack("<IBBBBB", 1, 2, 3, 4, 5, 6) + b"\x00\x00")
        self.assertEqual(mavframes.decode_telemetry(f)["name"], "HEARTBEAT")


class TestMonitorSnapshot(unittest.TestCase):
    def test_telemetry_captured(self):
        stats = monitor.MonitorStats()
        payload = struct.pack("<Iffffff", 1000, 1.0, 2.0, -2.5, 0, 0, -0.1)
        stats.feed(mavframes.build_frame_v2(32, payload))
        self.assertIn("LOCAL_POSITION_NED", stats.telemetry)
        self.assertAlmostEqual(stats.telemetry["LOCAL_POSITION_NED"]["y"], 2.0)

    def test_probe_not_decoded_as_telemetry(self):
        stats = monitor.MonitorStats()
        stats.feed(mavframes.build_probe_frame(1, 100))
        self.assertEqual(stats.mav_frames[0], 1)     # кадр учтён
        self.assertEqual(stats.telemetry, {})        # но не как телеметрия

    def test_to_dict_shape(self):
        stats = monitor.MonitorStats()
        stats.feed(mavframes.build_frame_v2(0, struct.pack("<IBBBBB", 0, 1, 3, 0, 4, 3)))
        d = stats.to_dict()
        self.assertEqual(d["mav_frames"], {"HEARTBEAT": 1})
        self.assertIn("HEARTBEAT", d["telemetry"])
        self.assertEqual(d["telemetry"]["HEARTBEAT"]["type"], 1)
        for key in ("elapsed", "bytes_total", "bytes_per_sec", "crsf_frames",
                    "link_stats", "mav_bad_crc", "crsf_bad_crc"):
            self.assertIn(key, d)

    def test_to_dict_empty(self):
        d = monitor.MonitorStats().to_dict()
        self.assertEqual(d["mav_frames"], {})
        self.assertIsNone(d["link_stats"])


if __name__ == "__main__":
    unittest.main()
