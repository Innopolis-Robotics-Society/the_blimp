"""Тесты клиента консоли blimpnet-узла (tools/fleet/nodeconsole.py):
парсеры info/neighbors, имена узлов, ask_node — карта и контроль цепи."""

import unittest
from unittest import mock

import _ctx  # noqa: F401
import nodeconsole


class TestParsers(unittest.TestCase):
    def test_parse_neighbors(self):
        lines = [
            "0x0011  role=0  app_ver=1  hops=0  seen 119 мс назад (268 HELLO)",
            "0x0001  role=1  app_ver=3  hops=1  seen 4800 мс назад (12 HELLO)",
        ]
        nbs = nodeconsole.parse_neighbors(lines)
        self.assertEqual(len(nbs), 2)
        self.assertEqual(nbs[0], {"node_id": 0x0011, "role": 0, "app_ver": 1,
                                  "hops": 0, "last_seen_ms": 119, "hellos": 268})
        self.assertEqual(nbs[1]["node_id"], 0x0001)
        self.assertEqual(nbs[1]["hops"], 1)
        self.assertEqual(nbs[1]["last_seen_ms"], 4800)

    def test_parse_neighbors_empty_and_garbage(self):
        self.assertEqual(nodeconsole.parse_neighbors(
            ["соседей нет (ждём HELLO)"]), [])
        self.assertEqual(nodeconsole.parse_neighbors(["> ", "какой-то мусор"]), [])

    def test_parse_info(self):
        lines = [
            "node 0x0011  role=ground  channel=1  uart=on (baud 921600)  led=linked",
            "fw_ver=1  uptime=00:00:38  hello=200ms neighbor_timeout=400ms",
        ]
        info = nodeconsole.parse_info(lines)
        self.assertEqual(info["node_id"], 0x0011)
        self.assertEqual(info["role"], "ground")
        self.assertEqual(info["channel"], 1)
        self.assertEqual(info["fw_ver"], 1)
        self.assertEqual(info["uptime_s"], 38)

    def test_parse_info_not_ours(self):
        # чужая прошивка (DroneBridge и т.п.) — это не наша консоль
        self.assertIsNone(nodeconsole.parse_info(["MAVLink v2 heartbeat", "ok"]))
        self.assertIsNone(nodeconsole.parse_info([]))

    def test_node_names(self):
        self.assertEqual(nodeconsole.node_name(0x0011), "ESP борт1")
        self.assertEqual(nodeconsole.node_name(0x0001), "FC борт1")
        self.assertEqual(nodeconsole.node_name(0x0010), "ESP базы")
        self.assertEqual(nodeconsole.node_name(0x1234), "узел 0x1234")

    def test_read_response_skips_noise(self):
        # boot-лог/логи IDF отбрасываются, ответ — остаётся
        ser = mock.MagicMock()
        chunks = [b"I (523) blimp: node up (fw 1)\r\nnode 0x0011  role=ground  channel=1\r\n> "]
        ser.read.side_effect = lambda n: chunks.pop(0) if chunks else b""
        lines = nodeconsole.read_response(ser, "info")
        self.assertEqual(lines, ["node 0x0011  role=ground  channel=1"])

    def test_discover_chain_retries_neighbors(self):
        # после hard-reset (esptool) таблица соседей пуста — ждём повтора
        nb = ["0x0011  role=0  app_ver=1  hops=0  seen 5 мс назад (3 HELLO)"]
        calls = {"n": 0}

        def fake_cmd(port, command, timeout=2.0):
            if command == "info":
                return ["node 0x0012  role=air  channel=1  uart=on (baud 921600)  led=linked",
                        "fw_ver=1  uptime=00:00:03  hello=200ms neighbor_timeout=400ms"]
            calls["n"] += 1
            return [] if calls["n"] < 3 else nb

        with mock.patch.object(nodeconsole, "console_command",
                               side_effect=fake_cmd), \
             mock.patch.object(nodeconsole.time, "sleep"):
            chain = nodeconsole.discover_chain("/dev/ttyACM0")
        self.assertTrue(chain["ok"])
        self.assertEqual(calls["n"], 3)          # два пустых + один с соседом
        self.assertEqual(chain["neighbors"][0]["node_id"], 0x0011)

    def test_ask_node_formats_gateway_command(self):
        with mock.patch.object(nodeconsole, "console_command",
                               return_value=["pong"]) as cc:
            lines = nodeconsole.ask_node("/dev/ttyACM0", 0x0011, "stats")
        self.assertEqual(lines, ["pong"])
        cc.assert_called_once_with("/dev/ttyACM0", "ask 0x0011 stats",
                                   timeout=3.5)


if __name__ == "__main__":
    unittest.main()
