"""Тесты doctor: разбор usbipd, рекомендации, отчёт."""

import _ctx  # noqa: F401
import unittest
from unittest import mock

import doctor
from safeio import PortInfo, PortProbe

USBIPD_SAMPLE = """\
BUSID  VID:PID    DEVICE                                                        STATE
1-2    303a:1001  USB JTAG/serial debug unit                                    Not attached
1-7    1209:5740  RadioMaster TX12                                             Shared
2-3    1a86:55d3  USB Single Serial (COM5)                                      Attached
"""


class TestParseUsbipd(unittest.TestCase):
    def test_sample(self):
        devices = doctor.parse_usbipd_list(USBIPD_SAMPLE)
        self.assertEqual(len(devices), 3)
        self.assertEqual(devices[0].busid, "1-2")
        self.assertEqual(devices[0].state, "Not attached")
        self.assertEqual(devices[1].state, "Shared")
        self.assertEqual(devices[2].vid_pid, "1a86:55d3")
        self.assertEqual(devices[2].vid, 0x1A86)

    def test_garbage_lines_skipped(self):
        self.assertEqual(doctor.parse_usbipd_list("hello\nworld\n"), [])


class TestRecommendations(unittest.TestCase):
    def _report(self, usbipd=None, ports=None, probes=None):
        rep = doctor.DoctorReport()
        rep.usbipd = usbipd or []
        rep.ports = ports or []
        rep.probes = probes or {}
        doctor._recommend(rep)
        return rep

    def test_shared_device_needs_attach(self):
        dev = doctor.UsbipdDevice("2-3", "1a86:55d3", "USB Single Serial", "Shared")
        rep = self._report(usbipd=[dev])
        self.assertTrue(any("usbipd.exe attach --wsl --busid 2-3" in r
                            for r in rep.recommendations))

    def test_zombie_port_warning(self):
        ports = [PortInfo(device="/dev/ttyACM0", description="CH343")]
        probes = {"/dev/ttyACM0": PortProbe("/dev/ttyACM0", alive=False, zombie=True)}
        rep = self._report(ports=ports, probes=probes)
        self.assertTrue(any("ЗОМБИ" in r for r in rep.recommendations))

    def test_all_good(self):
        ports = [PortInfo(device="/dev/ttyACM0")]
        probes = {"/dev/ttyACM0": PortProbe("/dev/ttyACM0", alive=True)}
        rep = self._report(usbipd=[doctor.UsbipdDevice("2-3", "1a86:55d3", "CH343", "Attached")],
                           ports=ports, probes=probes)
        self.assertEqual(rep.recommendations, ["всё в порядке: узлы видны и открываются"])

    def test_format_report(self):
        rep = self._report(ports=[PortInfo(device="/dev/ttyACM0", description="CH343")],
                           probes={"/dev/ttyACM0": PortProbe("/dev/ttyACM0", alive=True)})
        text = doctor.format_report(rep)
        self.assertIn("/dev/ttyACM0", text)
        self.assertIn("ЖИВОЙ", text)
        self.assertIn("рекомендации", text)


class TestCollect(unittest.TestCase):
    def test_collect_mocked(self):
        usbipd = [doctor.UsbipdDevice("1-7", "1209:5740", "RadioMaster", "Shared")]
        ports = [PortInfo(device="/dev/ttyACM0")]
        probe = PortProbe("/dev/ttyACM0", alive=True)
        with mock.patch("doctor.usbipd_list", return_value=(usbipd, "")), \
             mock.patch("doctor.list_serial_ports", return_value=ports), \
             mock.patch("doctor.probe_port", return_value=probe):
            rep = doctor.collect()
        self.assertEqual(len(rep.usbipd), 1)
        self.assertTrue(rep.probes["/dev/ttyACM0"].alive)


if __name__ == "__main__":
    unittest.main()
