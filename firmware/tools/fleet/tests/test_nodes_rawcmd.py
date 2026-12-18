"""Тесты реестра узлов (nodes) и сырого вывода (rawcmd)."""

import _ctx  # noqa: F401
import tempfile
import unittest
from pathlib import Path

import nodes
import rawcmd


class TestRegistry(unittest.TestCase):
    def test_missing_file_is_empty(self):
        with tempfile.TemporaryDirectory() as td:
            self.assertEqual(nodes.load_registry(Path(td) / "nope.csv"), {})

    def test_load_and_resolve(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "nodes.csv"
            p.write_text("name,port,busid\n"
                         "gnd,/dev/ttyACM0,1-7\n"
                         "air1,/dev/ttyACM1,\n"
                         "# комментарий,x,y\n")
            reg = nodes.load_registry(p)
            self.assertEqual(set(reg), {"gnd", "air1"})
            self.assertEqual(reg["gnd"].busid, "1-7")
            self.assertEqual(nodes.resolve_node("gnd", reg), "/dev/ttyACM0")
            # путь порта проходит напрямую, даже если его нет в реестре
            self.assertEqual(nodes.resolve_node("/dev/ttyUSB5", reg), "/dev/ttyUSB5")

    def test_unknown_node(self):
        with self.assertRaises(nodes.NodeError):
            nodes.resolve_node("nope", {})

    def test_bad_registry_line(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "nodes.csv"
            p.write_text("name,port\nonlyname\n")
            with self.assertRaises(nodes.NodeError):
                nodes.load_registry(p)

    def test_network_node_host_column(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "nodes.csv"
            p.write_text("name,port,busid,host\n"
                         "air5,,,192.168.0.21\n"
                         "air6,rfc2217://192.168.0.10:4001,,192.168.0.22\n")
            reg = nodes.load_registry(p)
            self.assertEqual(reg["air5"].host, "192.168.0.21")
            self.assertEqual(reg["air5"].port, "")
            self.assertEqual(reg["air6"].port, "rfc2217://192.168.0.10:4001")
            self.assertEqual(nodes.resolve_host("air6", reg), "192.168.0.22")
            # узел без serial-порта не резолвится как порт
            with self.assertRaises(nodes.NodeError):
                nodes.resolve_node("air5", reg)

    def test_resolve_target(self):
        reg = {"gnd": nodes.NodeDef(name="gnd", port="/dev/ttyACM0")}
        self.assertEqual(nodes.resolve_target("gnd", reg).port, "/dev/ttyACM0")
        self.assertEqual(nodes.resolve_target("/dev/ttyUSB5", reg).port,
                         "/dev/ttyUSB5")
        self.assertTrue(nodes.is_network_port("rfc2217://h:1"))
        self.assertFalse(nodes.is_network_port("/dev/ttyACM0"))
        # адрес узла в сети (IPv4/DNS с точкой) — прямой таргет
        t = nodes.resolve_target("192.168.2.1", reg)
        self.assertEqual(t.host, "192.168.2.1")
        t = nodes.resolve_target("192.168.2.1:8080", reg)
        self.assertEqual(t.host, "192.168.2.1:8080")
        t = nodes.resolve_target("dronebridge.local", reg)
        self.assertEqual(t.host, "dronebridge.local")
        # имя без точки — не хост: нужна запись в реестре
        with self.assertRaises(nodes.NodeError):
            nodes.resolve_target("air9", reg)

    def test_resolve_host_explicit_wins(self):
        reg = {"air5": nodes.NodeDef(name="air5", port="", host="10.0.0.5")}
        self.assertEqual(nodes.resolve_host("air5", reg), "10.0.0.5")
        self.assertEqual(nodes.resolve_host("air5", reg, explicit="10.0.0.9"),
                         "10.0.0.9")
        with self.assertRaises(nodes.NodeError):
            nodes.resolve_host("gnd", reg)


class TestRawCmd(unittest.TestCase):
    def test_parse_hex(self):
        self.assertEqual(rawcmd.parse_data("fd 01 02", as_hex=True), b"\xfd\x01\x02")
        self.assertEqual(rawcmd.parse_data("fd0102", as_hex=True), b"\xfd\x01\x02")
        with self.assertRaises(rawcmd.CmdError):
            rawcmd.parse_data("zz", as_hex=True)

    def test_parse_text(self):
        self.assertEqual(rawcmd.parse_data("hello"), b"hello")

    def test_hexdump(self):
        out = rawcmd.hexdump(b"\x00\x41\x42")
        self.assertIn("00 41 42", out)
        self.assertIn("|.AB|", out)

    def test_run_raw(self):
        class FakeSer:
            def __init__(self):
                self.written = b""
                self.n = 0

            def write(self, data):
                self.written += data

            def read(self, n):
                self.n += 1
                return b"pong" if self.n == 1 else b""

        ser = FakeSer()
        got = rawcmd.run_raw(ser, b"ping", wait_s=0.05)
        self.assertEqual(ser.written, b"ping")
        self.assertEqual(got, b"pong")


if __name__ == "__main__":
    unittest.main()
