"""Тесты MAVLink-сборки/разбора (mavframes)."""

import _ctx  # noqa: F401
import unittest

import mavframes


class TestCrc(unittest.TestCase):
    def test_x25_known(self):
        # CRC-16/MCRF4XX (init 0xFFFF, без финального XOR) — как mavlink_crc_accumulate:
        # проверочное значение "123456789" = 0x6F91
        self.assertEqual(mavframes.x25_crc(b"123456789"), 0x6F91)

    def test_heartbeat_frame_matches_pymavlink_if_present(self):
        try:
            import io
            from pymavlink.dialects.v20 import common as common_dialect
        except Exception:  # noqa: BLE001 — pymavlink опционален
            self.skipTest("pymavlink не установлен")
        # порядок полей HEARTBEAT на проводе: custom_mode(u32) первым
        payload = (0).to_bytes(4, "little") + bytes([6, 0, 0, 0, 3])
        frame = mavframes.build_frame_v2(0, payload, seq=1, sysid=1, compid=1)
        mav = common_dialect.MAVLink(io.BytesIO(), srcSystem=1, srcComponent=1)
        mav.seq = 1
        msg = common_dialect.MAVLink_heartbeat_message(
            type=6, autopilot=0, base_mode=0, custom_mode=0,
            system_status=0, mavlink_version=3)
        expected = msg.pack(mav)
        self.assertEqual(frame, expected)


class TestBuildParse(unittest.TestCase):
    def test_roundtrip(self):
        payload = bytes(range(9))
        raw = mavframes.build_frame_v2(30, payload, seq=7, sysid=11, compid=12)
        frames = mavframes.MavlinkParser().feed(raw)
        self.assertEqual(len(frames), 1)
        f = frames[0]
        self.assertEqual((f.msgid, f.payload, f.seq, f.sysid, f.compid),
                         (30, payload, 7, 11, 12))
        self.assertEqual(f.crc_ok, True)

    def test_unknown_msgid_crc_unverified(self):
        raw = mavframes.build_frame_v2(12345, bytes(5))
        frames = mavframes.MavlinkParser().feed(raw)
        self.assertEqual(len(frames), 1)
        self.assertIsNone(frames[0].crc_ok)

    def test_bad_crc_dropped(self):
        raw = bytearray(mavframes.build_frame_v2(0, bytes(9)))
        raw[-1] ^= 0xFF
        parser = mavframes.MavlinkParser()
        frames = parser.feed(bytes(raw))
        self.assertEqual(frames, [])
        self.assertEqual(parser.bad_crc, 1)

    def test_split_and_garbage(self):
        raw = b"\x00\x01\x02" + mavframes.build_frame_v2(0, bytes(9), seq=1) + \
              b"\x99" + mavframes.build_frame_v2(77, bytes(3), seq=2)
        parser = mavframes.MavlinkParser()
        frames = []
        for i in range(0, len(raw), 5):
            frames += parser.feed(raw[i:i + 5])
        self.assertEqual([f.msgid for f in frames], [0, 77])
        self.assertGreater(parser.resyncs, 0)

    def test_v1_frame(self):
        # MAVLink v1: FE len seq sysid compid msgid payload ck16
        import struct
        payload = bytes([1, 2, 3])
        body = bytes([len(payload), 0, 1, 1, 30]) + payload
        crc = mavframes.x25_crc(body)
        crc = mavframes.x25_crc(bytes([39]), crc)  # crc_extra ATTITUDE
        raw = bytes([0xFE]) + body + struct.pack("<H", crc)
        frames = mavframes.MavlinkParser().feed(raw)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].msgid, 30)
        self.assertEqual(frames[0].crc_ok, True)


class TestProbe(unittest.TestCase):
    def test_probe_roundtrip(self):
        raw = mavframes.build_probe_frame(seq=42, ms=123456)
        frames = mavframes.MavlinkParser().feed(raw)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].crc_ok, True)  # валидный HEARTBEAT
        self.assertEqual(mavframes.match_probe(frames[0]), (42, 123456))

    def test_real_heartbeat_is_not_probe(self):
        # настоящий HEARTBEAT (ArduPilot) не должен совпасть с probe
        raw = mavframes.build_frame_v2(0, (1234).to_bytes(4, "little") + bytes([2, 3, 0, 0, 3]))
        frames = mavframes.MavlinkParser().feed(raw)
        self.assertIsNone(mavframes.match_probe(frames[0]))


if __name__ == "__main__":
    unittest.main()
