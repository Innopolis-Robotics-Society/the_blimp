"""Тесты time sync blimpnet v1: конвергенция, outlier'ы, stale, step.
Сценарии 1:1 с tests/test_net_timesync.cpp.
"""

import unittest

from tools.blimpnet.timesync import (
    STALE_MS,
    STEP_THRESHOLD_MS,
    TimeSyncClient,
    make_time_sync_request,
    make_time_sync_response,
    parse_time_sync_request,
    parse_time_sync_response,
)


class TestPayload(unittest.TestCase):
    def test_request_roundtrip(self):
        raw = make_time_sync_request(0x12345678)
        self.assertEqual(len(raw), 4)
        self.assertEqual(parse_time_sync_request(raw), 0x12345678)
        self.assertIsNone(parse_time_sync_request(raw[:-1]))

    def test_response_roundtrip(self):
        raw = make_time_sync_response(1, 2, 3)
        self.assertEqual(len(raw), 12)
        self.assertEqual(parse_time_sync_response(raw), (1, 2, 3))
        self.assertIsNone(parse_time_sync_response(raw[:-1]))


class TestTimeSyncClient(unittest.TestCase):
    def test_converges_to_master_clock(self):
        # Часы слейва спешат на 500 мс; RTT = 2 мс. offset ≈ -500.
        client = TimeSyncClient()
        req = client.make_request(1500)
        t1 = parse_time_sync_request(req)
        resp = make_time_sync_response(t1, 1000, 1000)  # часы мастера
        self.assertTrue(client.on_response(resp, 1502))
        self.assertTrue(client.is_synced(1502))
        self.assertAlmostEqual(client.network_time(1502), 1000, delta=2)

        # Повторный обмен стабилен.
        req = client.make_request(2500)
        t1 = parse_time_sync_request(req)
        resp = make_time_sync_response(t1, 2000, 2000)
        self.assertTrue(client.on_response(resp, 2502))
        self.assertAlmostEqual(client.network_time(2502), 2000, delta=2)
        self.assertEqual(client.sample_count, 2)
        self.assertEqual(client.step_count, 0)

    def test_rejects_outliers_and_foreign_replies(self):
        client = TimeSyncClient()
        t1 = parse_time_sync_request(client.make_request(1000))

        # Чужой t1 — отбрасывается.
        self.assertFalse(client.on_response(
            make_time_sync_response(t1 - 1, 500, 500), 1001))
        self.assertEqual(client.reject_count, 1)

        # Ответ без запроса — отбрасывается.
        fresh = TimeSyncClient()
        self.assertFalse(fresh.on_response(make_time_sync_response(1, 2, 2), 3))

        # Outlier: RTT 500 мс — образец мимо.
        t1 = parse_time_sync_request(client.make_request(2000))
        self.assertFalse(client.on_response(
            make_time_sync_response(t1, 1000, 1000), 2500))
        self.assertEqual(client.reject_count, 2)
        self.assertFalse(client.is_synced(2500))

    def test_stale_and_steps(self):
        client = TimeSyncClient()
        t1 = parse_time_sync_request(client.make_request(1000))
        self.assertTrue(client.on_response(
            make_time_sync_response(t1, 1000, 1000), 1000))
        self.assertTrue(client.is_synced(1000))
        self.assertTrue(client.is_synced(1000 + STALE_MS))
        # Рассинхрон: свежих образцов давно не было.
        self.assertFalse(client.is_synced(1000 + STALE_MS + 1))

        # Скачок offset > STEP_THRESHOLD_MS — step.
        t1 = parse_time_sync_request(client.make_request(3000))
        self.assertTrue(client.on_response(
            make_time_sync_response(t1, 5500, 5500), 3000))
        self.assertEqual(client.step_count, 1)
        self.assertEqual(client.offset_ms, 2500)
        self.assertEqual(client.network_time(3000), 5500)


if __name__ == "__main__":
    unittest.main()
