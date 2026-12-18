"""Клиент консоли blimpnet-узла: info/neighbors/ask_node — контроль и карта цепи.

Дашборд показывает все элементы цепи: узлы на USB опрашиваются напрямую; их
соседи из HELLO-таблицы blimpnet — узлы, доступные только по эфиру
(ESP бортов, FC, база). Они попадают в список как «эфир через <узел>».
Имена — по адресации docs/p2p-network.md. Удалённые узлы управляются через
`ask_node` (RPC поверх blimpnet): команда консоли узла выполняется на нём и
возвращается текстом.

Консоль узла: 115200 8N1, текстовые команды, ответ — строки до промпта "> ".
Порт открывается только через safeio.open_checked (защита от зомби-портов).

Имя модуля — nodeconsole (НЕ blimpnet): пакет tools/blimpnet/ — это
Python-зеркало протокола, а здесь клиент консоли конкретного узла.
"""

from __future__ import annotations

import re
import time
from typing import TypedDict

import safeio

CONSOLE_BAUD = 115200
PROMPT = "> "

# Сосед считается онлайн, пока HELLO свежее: требование — потеря соседа
# ≤500 мс, и бейдж «онлайн» не должен жить дольше.
ONLINE_LAST_SEEN_MS = 500

# Имена узлов по адресации docs/p2p-network.md.
NODE_NAMES = {
    0x0000: "база RP5",
    0x0001: "FC борт1",
    0x0002: "FC борт2",
    0x0010: "ESP базы",
    0x0011: "ESP борт1",
    0x0012: "ESP борт2",
    0x0021: "ELRS RX борт1",
    0x0022: "ELRS RX борт2",
}

ROLE_NAMES = {0: "база/земля", 1: "борт"}


class NeighborInfo(TypedDict):
    """Сосед из HELLO-таблицы узла."""

    node_id: int
    role: int
    app_ver: int
    hops: int
    last_seen_ms: int
    hellos: int


class NodeChain(TypedDict):
    """Цепь с точки зрения узла: его инфо + соседи (весь blimpnet-эфир)."""

    ok: bool
    info: dict | None
    neighbors: list[NeighborInfo]


# Соседи: "  0x0011  role=0  app_ver=1  hops=0  seen 119 мс назад (268 HELLO)"
_NEIGHBOR_RE = re.compile(
    r"^0x([0-9A-Fa-f]{1,4})\s+role=(\d+)\s+app_ver=(\d+)\s+hops=(\d+)"
    r"\s+seen\s+(\d+)\s*\S*\s*\S*\s*\((\d+)\s*HELLO\)")

# Инфо: "node 0x0011  role=ground  channel=1  uart=on (baud 921600)  led=linked"
_INFO_RE = re.compile(
    r"^node\s+0x([0-9A-Fa-f]{1,4})\s+role=(\S+)\s+channel=(\d+)")
# Вторая строка info: "fw_ver=1  uptime=00:00:38  hello=200ms ..."
_FW_UPTIME_RE = re.compile(
    r"fw_ver=(\d+)\s+uptime=(\d+):(\d+):(\d+)")

# Служебный мусор консоли: логи IDF и ROM-загрузка (опрос через esptool
# перед этим ресетит плату — в буфере окажется boot-лог).
_LOG_LINE_RE = re.compile(r"^[IWE] \(\d+\) ")
_BOOT_PREFIXES = ("rst:", "load:", "entry ", "Build:", "ESP-ROM",
                  "Saved PC", "SPIWP:", "mode:DIO")


def _is_noise(line: str) -> bool:
    return (line.startswith(_BOOT_PREFIXES) or _LOG_LINE_RE.match(line)
            or "vaddr=" in line or "paddr=" in line)


def node_name(node_id: int) -> str:
    """Имя узла по адресации blimpnet (docs/p2p-network.md)."""
    return NODE_NAMES.get(node_id, f"узел 0x{node_id:04X}")


def role_name(role: int) -> str:
    return ROLE_NAMES.get(role, str(role))


def read_response(ser, command: str, timeout: float = 2.0) -> list[str]:
    """Отправить команду в ОТКРЫТЫЙ порт консоли → строки ответа до промпта.

    Общий разбор для всех инструментов (fleet и tools/esp_node.py): отбрасывает
    эхо, промпт, бинарный мусор и логи загрузки.
    """
    time.sleep(0.1)
    ser.reset_input_buffer()
    ser.write((command + "\n").encode())
    ser.flush()
    lines: list[str] = []
    buf = b""
    deadline = time.time() + timeout
    while time.time() < deadline:
        chunk = ser.read(256)
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            text = raw.decode(errors="replace").strip()
            if text.startswith(PROMPT):
                text = text[len(PROMPT):].strip()
            if text == PROMPT.strip():
                return lines
            if text and not _is_noise(text):
                lines.append(text)
    return lines


def console_command(port: str, command: str, timeout: float = 2.0) -> list[str]:
    """Одна команда консоли узла → строки ответа (без эха и промпта).

    Не наша консоль (чужая прошивка/тишина) — вернёт [] или бросит ошибку.
    """
    ser = safeio.open_checked(port, baud=CONSOLE_BAUD)
    try:
        return read_response(ser, command, timeout=timeout)
    finally:
        ser.close()


def parse_neighbors(lines: list[str]) -> list[NeighborInfo]:
    """Строки 'neighbors' → [NeighborInfo]."""
    out: list[NeighborInfo] = []
    for ln in lines:
        m = _NEIGHBOR_RE.match(ln)
        if m:
            out.append({
                "node_id": int(m.group(1), 16),
                "role": int(m.group(2)),
                "app_ver": int(m.group(3)),
                "hops": int(m.group(4)),
                "last_seen_ms": int(m.group(5)),
                "hellos": int(m.group(6)),
            })
    return out


def parse_info(lines: list[str]) -> dict | None:
    """Строки 'info' → {node_id, role, channel, fw_ver, uptime_s} или None."""
    info: dict = {}
    for ln in lines:
        m = _INFO_RE.match(ln)
        if m:
            info["node_id"] = int(m.group(1), 16)
            info["role"] = m.group(2)
            info["channel"] = int(m.group(3))
            continue
        m = _FW_UPTIME_RE.search(ln)
        if m:
            info["fw_ver"] = int(m.group(1))
            info["uptime_s"] = (int(m.group(2)) * 3600 + int(m.group(3)) * 60
                                + int(m.group(4)))
    return info if "node_id" in info else None


def discover_chain(port: str, tries: int = 4, pause: float = 0.7) -> NodeChain:
    """Цепь с точки зрения узла: его инфо + соседи (весь blimpnet-эфир).

    ok=False — консоль не отвечает как наша (чужая прошивка, нет порта).
    Соседи опрашиваются с повторами: fleet discover перед этим гоняет esptool,
    он делает hard-reset платы — таблица соседей заполняется за ~1 с.
    """
    try:
        info = parse_info(console_command(port, "info"))
        if info is None:
            return {"ok": False, "info": None, "neighbors": []}
        neighbors: list[NeighborInfo] = []
        for _ in range(tries):
            neighbors = parse_neighbors(console_command(port, "neighbors"))
            if neighbors:
                break
            time.sleep(pause)
        return {"ok": True, "info": info, "neighbors": neighbors}
    except Exception:
        return {"ok": False, "info": None, "neighbors": []}


def ask_node(port: str, node_id: int, command: str,
             timeout: float = 3.5) -> list[str]:
    """Выполнить команду консоли на удалённом узле через шлюз (ask <id> <cmd>).

    Шлюз — узел на USB с нашей прошивкой; команда уходит blimpnet'ом на
    node_id, ответ возвращается текстом (полный контроль узла по эфиру).
    """
    return console_command(port, f"ask 0x{node_id:04X} {command}",
                           timeout=timeout)
