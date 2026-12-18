"""fleet monitor — снять трафик узла и показать статистику.

Поток парсится одновременно как MAVLink (mavframes) и CRSF (crsf): парсеры
устойчивы к мусору и независимо ресинхронизируются. Показываются:
байты/кадры/с, кадры по типам, LQ/RSSI из CRSF Link Statistics (если приёмник
шлёт их в поток), ошибки CRC.

Порты открываются ТОЛЬКО после безопасной проверки (cli.py -> safeio.probe_port).
"""

from __future__ import annotations

import sys
import time
from collections import Counter
from dataclasses import asdict, dataclass, field

import crsf
import mavframes

try:  # pymavlink опционален — только для красивых имён сообщений
    from pymavlink.dialects.v20.common import mavlink_map as _MAVLINK_MAP
except Exception:  # noqa: BLE001 — pymavlink может отсутствовать
    _MAVLINK_MAP = {}


def msg_name(msgid: int) -> str:
    if msgid in mavframes.MSG_NAMES:
        return mavframes.MSG_NAMES[msgid]
    if msgid in _MAVLINK_MAP:
        return _MAVLINK_MAP[msgid].name
    return f"#{msgid}"


@dataclass
class MonitorStats:
    """Агрегированная статистика потока."""
    started: float = field(default_factory=time.monotonic)
    bytes_total: int = 0
    mav_frames: Counter = field(default_factory=Counter)   # msgid -> count
    crsf_frames: Counter = field(default_factory=Counter)  # тип -> count
    link_stats: crsf.LinkStats | None = None
    mav_bad_crc: int = 0
    crsf_bad_crc: int = 0
    # последние значения телеметрии: имя сообщения -> {поле: значение}
    telemetry: dict = field(default_factory=dict)

    _mav: mavframes.MavlinkParser = field(default_factory=mavframes.MavlinkParser)
    _crsf: crsf.CrsfParser = field(default_factory=crsf.CrsfParser)

    def feed(self, data: bytes) -> None:
        """Добавить сырые байты из порта."""
        self.bytes_total += len(data)
        for frame in self._mav.feed(data):
            self.mav_frames[frame.msgid] += 1
            if mavframes.match_probe(frame) is None:  # probe-кадры — не телеметрия
                tel = mavframes.decode_telemetry(frame)
                if tel is not None:
                    self.telemetry[tel["name"]] = tel["values"]
        for frame in self._crsf.feed(data):
            self.crsf_frames[frame.frame_type] += 1
            stats = crsf.decode_link_stats(frame)
            if stats is not None:
                self.link_stats = stats
        self.mav_bad_crc = self._mav.bad_crc
        self.crsf_bad_crc = self._crsf.bad_crc

    @property
    def elapsed(self) -> float:
        return max(time.monotonic() - self.started, 1e-6)

    def counts_line(self) -> str:
        parts = []
        if self.mav_frames:
            top = ", ".join(f"{msg_name(m)} {n}" for m, n in self.mav_frames.most_common(5))
            parts.append(f"mavlink: {sum(self.mav_frames.values())} кадров ({top})")
        if self.crsf_frames:
            top = ", ".join(f"{crsf.FRAME_NAMES.get(t, hex(t))} {n}"
                            for t, n in self.crsf_frames.most_common(5))
            parts.append(f"crsf: {sum(self.crsf_frames.values())} кадров ({top})")
        if self.link_stats:
            ls = self.link_stats
            parts.append(f"LQ {ls.uplink_lq}% RSSI {ls.uplink_rssi1}/{ls.uplink_rssi2} dBm "
                         f"SNR {ls.uplink_snr} dB rf_mode {ls.rf_mode}")
        return " | ".join(parts) if parts else "кадров нет"

    def snapshot_line(self) -> str:
        """Одна строка периодического отчёта."""
        rate = self.bytes_total / self.elapsed
        return (f"[{self.elapsed:6.1f}с] {self.bytes_total} байт ({rate:.0f} Б/с) "
                f"{self.counts_line()}")

    def summary(self) -> str:
        """Итоговый отчёт."""
        lines = [
            f"итог за {self.elapsed:.1f}с: {self.bytes_total} байт "
            f"({self.bytes_total / self.elapsed:.0f} Б/с)",
            "  " + self.counts_line(),
        ]
        if self.mav_bad_crc or self.crsf_bad_crc:
            lines.append(f"  ошибки crc: mavlink {self.mav_bad_crc}, crsf {self.crsf_bad_crc}")
        return "\n".join(lines)

    def to_dict(self) -> dict:
        """Снимок статистики в JSON-виде (для веб-интерфейса)."""
        return {
            "elapsed": round(self.elapsed, 2),
            "bytes_total": self.bytes_total,
            "bytes_per_sec": round(self.bytes_total / self.elapsed, 1),
            "mav_frames": {msg_name(m): n for m, n in self.mav_frames.most_common()},
            "crsf_frames": {crsf.FRAME_NAMES.get(t, f"0x{t:02x}"): n
                            for t, n in self.crsf_frames.most_common()},
            "link_stats": asdict(self.link_stats) if self.link_stats else None,
            "telemetry": {name: dict(vals) for name, vals in self.telemetry.items()},
            "mav_bad_crc": self.mav_bad_crc,
            "crsf_bad_crc": self.crsf_bad_crc,
        }


def run_monitor(ser, duration: float | None = None, interval: float = 2.0,
                out=sys.stdout) -> MonitorStats:
    """Собирать статистику с открытого serial-порта.

    duration=None — до Ctrl+C. interval — период мгновенных отчётов.
    """
    stats = MonitorStats()
    deadline = time.monotonic() + duration if duration else None
    next_report = time.monotonic() + interval
    try:
        while True:
            data = ser.read(256)
            if data:
                stats.feed(data)
            now = time.monotonic()
            if now >= next_report:
                print(stats.snapshot_line(), file=out, flush=True)
                next_report = now + interval
            if deadline and now >= deadline:
                break
    except KeyboardInterrupt:
        pass
    print(stats.summary(), file=out, flush=True)
    return stats
