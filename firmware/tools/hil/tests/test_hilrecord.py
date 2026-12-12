"""Тесты записи лога стенда (record.py): маппинг телеметрии, частота, collect."""

import unittest

from tools.hil.hillog import KNOWN_COLUMNS
from tools.hil.record import (
    MAV_MODE_FLAG_SAFETY_ARMED,
    StandRecorder,
    collect,
    us_to_norm,
)


class TestUsToNorm(unittest.TestCase):
    def test_crsf_scale(self):
        # масштаб core/rc/crsf.hpp: norm = (us - 1500) / 512
        self.assertAlmostEqual(us_to_norm(1500), 0.0)
        self.assertAlmostEqual(us_to_norm(2012), 1.0)
        self.assertAlmostEqual(us_to_norm(988), -1.0)


class TestRecorderMapping(unittest.TestCase):
    def feed_all(self, rec):
        rec.feed("LOCAL_POSITION_NED",
                 {"x": 1.0, "y": -2.0, "z": 3.0, "vx": 0.1, "vy": 0.2,
                  "vz": -0.5}, 0)
        rec.feed("ATTITUDE", {"roll": 0.1, "pitch": -0.2, "yaw": 1.5}, 0)
        rec.feed("SERVO_OUTPUT_RAW",
                 {"servo1_raw": 1000, "servo2_raw": 1100, "servo3_raw": 1200,
                  "servo4_raw": 1300}, 0)
        rec.feed("RC_CHANNELS",
                 {"chan1_raw": 1500, "chan2_raw": 2012, "chan3_raw": 988,
                  "chan4_raw": 1756, "chan5_raw": 1800}, 0)
        rec.feed("HEARTBEAT", {"base_mode": MAV_MODE_FLAG_SAFETY_ARMED}, 0)

    def test_message_fields_map_to_columns(self):
        rec = StandRecorder(rate_hz=10.0)
        self.feed_all(rec)
        row = rec.finish().rows[0]
        self.assertEqual(row["pos_x_m"], 1.0)
        self.assertEqual(row["pos_y_m"], -2.0)
        self.assertEqual(row["pos_z_m"], -3.0)      # NED z вниз -> зал z вверх
        self.assertEqual(row["vel_z_mps"], 0.5)     # знак vz тоже инвертируется
        self.assertAlmostEqual(row["roll_rad"], 0.1)
        self.assertAlmostEqual(row["yaw_rad"], 1.5)
        self.assertEqual(row["thr_m0"], 1000.0)
        self.assertEqual(row["thr_m3"], 1300.0)
        self.assertEqual(row["rc_roll"], 0.0)
        self.assertEqual(row["rc_yaw"], 0.5)        # (1756-1500)/512
        self.assertEqual(row["rc_arm_us"], 1800.0)
        self.assertEqual(row["armed"], 1.0)

    def test_disarmed_bit(self):
        rec = StandRecorder(rate_hz=10.0)
        rec.feed("HEARTBEAT", {"base_mode": 0}, 0)
        self.assertEqual(rec.finish().rows[0]["armed"], 0.0)

    def test_rc_channels_override_also_accepted(self):
        rec = StandRecorder(rate_hz=10.0)
        rec.feed("RC_CHANNELS_OVERRIDE",
                 {"chan1_raw": 2012, "chan2_raw": 1500, "chan3_raw": 1500,
                  "chan4_raw": 1500, "chan5_raw": 1000}, 0)
        row = rec.finish().rows[0]
        self.assertEqual(row["rc_roll"], 1.0)
        self.assertEqual(row["rc_arm_us"], 1000.0)

    def test_never_seen_signals_are_empty(self):
        rec = StandRecorder(rate_hz=10.0)
        rec.feed("ATTITUDE", {"roll": 0.1, "pitch": 0.0, "yaw": 0.0}, 0)
        log = rec.finish()
        row = log.rows[0]
        self.assertIsNone(row["pos_x_m"])
        self.assertIsNone(row["thr_m0"])
        self.assertIsNone(row["armed"])
        self.assertEqual(log.columns, KNOWN_COLUMNS)

    def test_ignored_fields_do_not_pollute(self):
        rec = StandRecorder(rate_hz=10.0)
        rec.feed("STATUSTEXT", {"text": "hello"}, 0)
        rec.feed("UNKNOWN_MESSAGE", {"foo": 1}, 0)
        self.assertEqual(len(rec.finish()), 1)  # отсчёт всё равно пишется


class TestRecorderRate(unittest.TestCase):
    def test_rows_at_fixed_rate(self):
        rec = StandRecorder(rate_hz=10.0)  # 100 мс
        for i in range(6):
            rec.feed("ATTITUDE", {"roll": 0.0, "pitch": 0.0, "yaw": float(i)},
                     i * 50000)  # сообщения вдвое чаще отсчётов
        log = rec.finish()
        self.assertEqual(log.t_us(), [0, 100000, 200000, 250000])
        # значения — последние известные на момент отсчёта (сообщения с
        # меткой <= t_us включительно): yaw=0, 2, 4, 5
        self.assertEqual(log.values("yaw_rad")[1], 2.0)
        self.assertEqual(log.values("yaw_rad")[-1], 5.0)

    def test_finish_emits_row_at_last_message(self):
        rec = StandRecorder(rate_hz=10.0)
        rec.feed("ATTITUDE", {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}, 0)
        rec.feed("ATTITUDE", {"roll": 0.0, "pitch": 0.0, "yaw": 1.0}, 50000)
        log = rec.finish()
        self.assertEqual(log.t_us(), [0, 50000])
        self.assertEqual(log.values("yaw_rad")[-1], 1.0)

    def test_invalid_rate(self):
        with self.assertRaises(ValueError):
            StandRecorder(rate_hz=0)


class FakeMsg:
    def __init__(self, msg_type, values, ts):
        self._type = msg_type
        self._values = values
        self._timestamp = ts

    def get_type(self):
        return self._type

    def to_dict(self):
        return dict(self._values)


class FakeConn:
    def __init__(self, messages):
        self._messages = list(messages)

    def recv_match(self, blocking=True, timeout=None):
        return self._messages.pop(0) if self._messages else None


class TestCollect(unittest.TestCase):
    def test_collect_from_fake_connection(self):
        conn = FakeConn([
            FakeMsg("ATTITUDE", {"roll": 0.0, "pitch": 0.0, "yaw": 0.5}, 100.0),
            FakeMsg("HEARTBEAT", {"base_mode": MAV_MODE_FLAG_SAFETY_ARMED},
                    100.1),
            FakeMsg("ATTITUDE", {"roll": 0.0, "pitch": 0.0, "yaw": 0.7},
                    100.2),
        ])
        rec = StandRecorder(rate_hz=10.0)
        count = collect(conn, rec, duration_s=60.0, max_messages=3)
        self.assertEqual(count, 3)
        log = rec.finish()
        self.assertEqual(log.t_us(), [0, 100000, 200000])
        self.assertEqual(log.values("armed")[-1], 1.0)
        self.assertEqual(log.values("yaw_rad")[-1], 0.7)


if __name__ == "__main__":
    unittest.main()
