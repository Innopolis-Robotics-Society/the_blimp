"""fleet doctor — состояние USB/serial-части стенда (WSL2 + usbipd).

Собирает: список usbipd-устройств (attach-статус), serial-порты WSL,
безопасную проверку каждого порта (probe в изолированном процессе) и
рекомендации (что attach'ить, что переткнуть).
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field

from safeio import PortInfo, PortProbe, list_serial_ports, probe_port, run

# Известные USB-идентификаторы нашей оснастки
KNOWN_VENDORS = {
    0x1A86: "WCH (CH343 — наши ESP32-S3)",
    0x303A: "Espressif (встроенный USB)",
    0x1209: "pid.codes (пульт RadioMaster)",
    0x0483: "STMicroelectronics (FC)",
}

_USBIPD_LINE_RE = re.compile(
    r"^(\S+)\s+([0-9a-fA-F]{4}:[0-9a-fA-F]{4})\s+(.*?)\s+"
    r"(Not attached|Attached|Shared|Detached)\s*$")


@dataclass
class UsbipdDevice:
    """Строка usbipd.exe list."""
    busid: str
    vid_pid: str
    device: str
    state: str

    @property
    def vid(self) -> int:
        return int(self.vid_pid.split(":")[0], 16)


@dataclass
class DoctorReport:
    usbipd: list[UsbipdDevice] = field(default_factory=list)
    usbipd_error: str = ""
    ports: list[PortInfo] = field(default_factory=list)
    probes: dict[str, PortProbe] = field(default_factory=dict)
    recommendations: list[str] = field(default_factory=list)


def parse_usbipd_list(text: str) -> list[UsbipdDevice]:
    """Разобрать вывод `usbipd.exe list` (заголовок + строки устройств)."""
    devices = []
    for line in text.splitlines():
        m = _USBIPD_LINE_RE.match(line.strip())
        if not m:
            continue
        busid, vid_pid, device, state = m.groups()
        devices.append(UsbipdDevice(busid=busid, vid_pid=vid_pid.lower(),
                                    device=device.strip(), state=state))
    return devices


def usbipd_list(timeout: float = 20.0) -> tuple[list[UsbipdDevice], str]:
    """Выполнить usbipd.exe list (WSL-interop). Возвращает (устройства, ошибка)."""
    result = run(["usbipd.exe", "list"], timeout=timeout)
    if result.timed_out:
        return [], "usbipd.exe list завис (Windows-сторона недоступна)"
    if result.error:
        return [], f"usbipd.exe не найден: {result.error}"
    if result.returncode != 0:
        return [], f"usbipd.exe list: {result.output.strip()[:200]}"
    return parse_usbipd_list(result.stdout), ""


def collect(probe: bool = True, probe_timeout: float = 10.0,
            usbipd_timeout: float = 20.0) -> DoctorReport:
    """Собрать полный отчёт состояния."""
    report = DoctorReport()
    report.usbipd, report.usbipd_error = usbipd_list(timeout=usbipd_timeout)
    report.ports = list_serial_ports()

    for port in report.ports:
        if probe:
            report.probes[port.device] = probe_port(port.device, timeout=probe_timeout)

    _recommend(report)
    return report


def _recommend(report: DoctorReport) -> None:
    recs = report.recommendations
    seen_ports = {p.device for p in report.ports}

    if report.usbipd_error:
        recs.append(f"usbipd: {report.usbipd_error} — проверьте, что usbipd-win установлен на Windows")
    elif not report.usbipd:
        recs.append("usbipd не видит устройств: выполните `usbipd list` в Windows и `usbipd bind --busid X-Y`")

    for dev in report.usbipd:
        if dev.state in ("Shared", "Detached", "Not attached") and dev.vid in KNOWN_VENDORS:
            recs.append(f"{dev.busid} ({dev.device}): state={dev.state} — подключить к WSL: "
                        f"`usbipd.exe attach --wsl --busid {dev.busid}`")

    for port in report.ports:
        probe = report.probes.get(port.device)
        if probe and probe.zombie:
            recs.append(f"{port.device}: ЗОМБИ-порт (probe завис) — НЕ открывать его; "
                        f"сделайте `usbipd.exe detach --busid X-Y` и переткните USB")
        elif probe and not probe.alive:
            recs.append(f"{port.device}: не открывается ({probe.detail}) — переткните USB / переподключите usbipd")

    if not report.ports:
        recs.append("serial-портов нет: подключите узлы по USB и выполните usbipd attach (см. tools/README.md)")

    if not recs:
        recs.append("всё в порядке: узлы видны и открываются")


def format_report(report: DoctorReport) -> str:
    """Человекочитаемый отчёт."""
    lines = ["== usbipd (Windows -> WSL) =="]
    if report.usbipd_error:
        lines.append(f"  ошибка: {report.usbipd_error}")
    elif not report.usbipd:
        lines.append("  устройств нет")
    for dev in report.usbipd:
        vendor = KNOWN_VENDORS.get(dev.vid, "")
        lines.append(f"  {dev.busid:6} {dev.vid_pid}  {dev.state:13} {dev.device} {('— ' + vendor) if vendor else ''}")

    lines.append("")
    lines.append("== serial-порты WSL ==")
    if not report.ports:
        lines.append("  нет (/dev/ttyACM*, /dev/ttyUSB*)")
    for port in report.ports:
        probe = report.probes.get(port.device)
        status = "не проверялся"
        if probe:
            status = "ЖИВОЙ" if probe.alive else ("ЗОМБИ!" if probe.zombie else f"мёртвый ({probe.detail})")
        lines.append(f"  {port.device:16} {port.description or '?':30} {status}")

    lines.append("")
    lines.append("== рекомендации ==")
    for rec in report.recommendations:
        lines.append(f"  - {rec}")
    return "\n".join(lines)
