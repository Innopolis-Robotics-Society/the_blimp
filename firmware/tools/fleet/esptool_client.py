"""Обёртка над esptool: chip-id, read-mac, прошивка, чтение flash.

esptool запускается ТОЛЬКО в подпроцессе через safeio.run() (с таймаутом) —
открытие порта происходит в этом подпроцессе, D-state основному процессу не
страшен.

Релиз DroneBridge: /tmp/dbesp32/DroneBridge_ESP32_v2_4_1_stable/<вариант>/,
вариант = имя чипа (esp32, esp32s3, esp32c3, ...) либо с суффиксом
_USBSerial / _noUARTConsole / _official. Если релиза нет — скачивается с
GitHub (сеть есть).
"""

from __future__ import annotations

import re
import urllib.request
import zipfile
from dataclasses import dataclass
from pathlib import Path

from safeio import RunResult, run

# где лежит esptool (вне репозитория, см. backlog/fleet-tool.md)
DEFAULT_ESPTOOL_CANDIDATES = (
    "/home/daniyar/blimp-workspace/blimp-tools-venv/bin/esptool",
    "esptool",
)

DEFAULT_RELEASE_ROOT = Path("/tmp/dbesp32")
DB_RELEASE_TAG = "v2.4.1"
DB_RELEASE_ZIP = "DroneBridge_ESP32_v2_4_1_stable"
DB_RELEASE_URL = (f"https://github.com/DroneBridge/ESP32/releases/download/"
                  f"{DB_RELEASE_TAG}/{DB_RELEASE_ZIP}.zip")

# Адрес раздела nvs в partitions.csv прошивки DroneBridge
NVS_PARTITION_OFFSET = 0x9000
NVS_PARTITION_SIZE = 0x6000


class EsptoolError(Exception):
    """esptool недоступен / не смог выполнить операцию."""


def find_esptool(explicit: str | None = None) -> str:
    """Путь к esptool: явный -> $FLEET_ESPTOOL -> известные места -> PATH."""
    if explicit:
        return explicit
    import os
    env = os.environ.get("FLEET_ESPTOOL")
    if env:
        return env
    for cand in DEFAULT_ESPTOOL_CANDIDATES:
        if cand == "esptool" or Path(cand).exists():
            return cand
    return "esptool"


@dataclass
class ChipInfo:
    """Идентификация чипа по данным esptool."""
    chip: str = ""        # 'esp32s3' (имя папки релиза)
    chip_pretty: str = "" # 'ESP32-S3'
    chip_id: str = ""     # '0x...'
    mac: str = ""


_CHIP_RE = re.compile(r"(?:Chip is|Detecting chip type\.\.\.)\s+(ESP32[A-Z0-9\-]*)", re.IGNORECASE)
_CHIP_ID_RE = re.compile(r"Chip ID:\s*(0x[0-9a-fA-F]+)")
_MAC_RE = re.compile(r"MAC:\s*([0-9a-fA-F]{2}(?::[0-9a-fA-F]{2}){5})")


def parse_chip_output(text: str) -> ChipInfo:
    """Разобрать вывод esptool (chip-id / read-mac / любой команды)."""
    info = ChipInfo()
    m = _CHIP_RE.search(text)
    if m:
        info.chip_pretty = m.group(1).upper().replace("ESP32-", "ESP32-")
        info.chip = m.group(1).lower().replace("-", "")
    m = _CHIP_ID_RE.search(text)
    if m:
        info.chip_id = m.group(1)
    m = _MAC_RE.search(text)
    if m:
        info.mac = m.group(1).lower()
    return info


@dataclass
class FlashImage:
    """Одна запись из flash_args.txt: адрес + файл."""
    addr: int
    path: str  # путь относительно каталога варианта (как в flash_args.txt)


def parse_flash_args(text: str) -> tuple[list[str], list[FlashImage]]:
    """Разобрать flash_args.txt релиза DroneBridge.

    Формат (из ESP-IDF): строка опций write_flash, затем строки
    '<адрес> <файл>'. Адреса могут быть без 0x (тогда это шестнадцатеричные
    литералы ESP-IDF).
    """
    options: list[str] = []
    images: list[FlashImage] = []
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("--") and not options:
            options = line.split()
            continue
        parts = line.split()
        if len(parts) != 2:
            raise EsptoolError(f"flash_args: не понял строку {line!r}")
        addr_s, path = parts
        addr = int(addr_s, 16) if addr_s.lower().startswith("0x") else int(addr_s, 16)
        images.append(FlashImage(addr=addr, path=path))
    if not images:
        raise EsptoolError("flash_args: не найдено ни одной записи для прошивки")
    return options, images


def resolve_image_file(variant_dir: Path, relpath: str) -> Path:
    """Найти бинарь: путь как в flash_args, иначе — по базовому имени.

    В zip релиза файлы лежат плоско, а flash_args ссылается на пути сборки
    (bootloader/bootloader.bin и т.п.).
    """
    direct = variant_dir / relpath
    if direct.exists():
        return direct
    flat = variant_dir / Path(relpath).name
    if flat.exists():
        return flat
    raise EsptoolError(f"не найден бинарь {relpath} в {variant_dir}")


def find_release_dir(variant: str, root: Path | None = None,
                     download: bool = True) -> Path:
    """Каталог варианта релиза; при необходимости скачать релиз с GitHub."""
    root = root or DEFAULT_RELEASE_ROOT
    release = root / DB_RELEASE_ZIP
    variant_dir = release / variant
    if not variant_dir.is_dir() and download:
        ensure_release(root)
    if not variant_dir.is_dir():
        available = sorted(p.name for p in release.iterdir()) if release.is_dir() else []
        raise EsptoolError(f"нет варианта {variant!r} в релизе; доступные: {available}")
    return variant_dir


def ensure_release(root: Path | None = None) -> Path:
    """Скачать и распаковать релиз DroneBridge (идемпотентно)."""
    root = root or DEFAULT_RELEASE_ROOT
    release = root / DB_RELEASE_ZIP
    if release.is_dir():
        return release
    root.mkdir(parents=True, exist_ok=True)
    zip_path = root / f"{DB_RELEASE_ZIP}.zip"
    if not zip_path.exists():
        try:
            urllib.request.urlretrieve(DB_RELEASE_URL, zip_path)
        except OSError as e:
            raise EsptoolError(f"не удалось скачать релиз {DB_RELEASE_URL}: {e}") from e
    with zipfile.ZipFile(zip_path) as zf:
        zf.extractall(root)
    if not release.is_dir():
        raise EsptoolError(f"в архиве нет каталога {DB_RELEASE_ZIP}/")
    return release


class Esptool:
    """Клиент esptool (все операции — в подпроцессе с таймаутом)."""

    def __init__(self, binary: str | None = None, baud: int = 460800,
                 connect_timeout: float = 60.0):
        self.binary = find_esptool(binary)
        self.baud = baud
        self.connect_timeout = connect_timeout

    def _run(self, port: str, args: list[str], timeout: float | None = None) -> RunResult:
        cmd = [self.binary, "--port", port, "--baud", str(self.baud), *args]
        result = run(cmd, timeout=timeout or self.connect_timeout)
        if result.error:
            raise EsptoolError(f"esptool не запустился: {result.error}")
        return result

    def identify(self, port: str) -> ChipInfo:
        """Chip type + Chip ID + MAC (три команды, каждая с таймаутом)."""
        result = self._run(port, ["chip-id"])
        if not result.ok:
            raise EsptoolError(f"{port}: нет ответа чипа: {result.output.strip()[-300:]}")
        info = parse_chip_output(result.output)
        mac_result = self._run(port, ["read-mac"])
        mac_info = parse_chip_output(mac_result.output)
        if mac_info.mac:
            info.mac = mac_info.mac
        return info

    def erase_flash(self, port: str) -> RunResult:
        return self._run(port, ["erase-flash"], timeout=120.0)

    def write_flash(self, port: str, options: list[str],
                    images: list[FlashImage], files: list[Path],
                    extra: list[str] | None = None) -> RunResult:
        """write_flash: опции + пары <адрес> <файл>."""
        args = ["write-flash", *options, *(extra or [])]
        for img, fpath in zip(images, files):
            args += [hex(img.addr), str(fpath)]
        return self._run(port, args, timeout=600.0)

    def read_flash(self, port: str, addr: int, size: int, out_path: Path) -> RunResult:
        return self._run(port, ["read-flash", hex(addr), hex(size), str(out_path)],
                         timeout=300.0)
