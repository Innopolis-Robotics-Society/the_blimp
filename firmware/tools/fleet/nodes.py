"""Реестр узлов сети: имя -> порт (serial или serial-over-IP) и host HTTP API.

Файл реестра — tools/fleet/nodes.csv (не обязателен):

    name,port,busid,host
    gnd,/dev/ttyACM0,1-7,
    air1,/dev/ttyACM1,1-8,
    air2,rfc2217://192.168.0.10:4001,,192.168.0.21

Колонки: name — имя узла; port — serial-порт (/dev/ttyACM0, COM3) либо
serial-over-IP URL (rfc2217://host:port, socket://host:port — прошивка через
сетевой шлюз esp_rfc2217_server без USB); busid — usbipd busid (для doctor);
host — адрес HTTP API узла (IP/DNS), когда узел в сети (Wi-Fi режим) —
для удалённых reboot/ota/provision.

Правила разрешения узла (resolve_node):
  - '/dev/...', 'COM*' или URL схемы — используется как порт напрямую;
  - иначе имя ищется в реестре;
  - --all — все узлы реестра (если есть) либо все найденные serial-порты.

Для сетевых операций (resolve_target/resolve_host): имя, не найденное в
реестре и не похожее на порт, трактуется как адрес узла (host).
"""

from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path

FLEET_DIR = Path(__file__).resolve().parent
DEFAULT_REGISTRY = FLEET_DIR / "nodes.csv"


NETWORK_PORT_SCHEMES = ("rfc2217://", "socket://", "tcp://")


@dataclass(frozen=True)
class NodeDef:
    name: str
    port: str = ""
    busid: str = ""
    host: str = ""      # адрес HTTP API узла (IP/DNS), если узел в сети


class NodeError(Exception):
    """Неизвестный узел / плохой реестр."""


def load_registry(path: str | Path | None = None) -> dict[str, NodeDef]:
    """Загрузить реестр узлов; отсутствующий файл = пустой реестр."""
    p = Path(path) if path else DEFAULT_REGISTRY
    nodes: dict[str, NodeDef] = {}
    if not p.exists():
        return nodes
    with p.open() as f:
        reader = csv.reader(f)
        for lineno, row in enumerate(reader, 1):
            if not row or row[0].strip().startswith("#") or row[0].strip() == "name":
                continue
            if not row[0].strip():
                raise NodeError(f"{p}:{lineno}: ожидается name,port[,busid[,host]]")
            port = row[1].strip() if len(row) > 1 else ""
            host = row[3].strip() if len(row) > 3 else ""
            if not port and not host:
                raise NodeError(f"{p}:{lineno}: нужен порт или host (узел без serial и без сети не управляем)")
            nodes[row[0].strip()] = NodeDef(
                name=row[0].strip(), port=port,
                busid=row[2].strip() if len(row) > 2 else "",
                host=host)
    return nodes


def is_network_port(port: str) -> bool:
    """Порт — serial-over-IP URL (rfc2217:// и т.п.), не локальный tty/COM."""
    return port.lower().startswith(NETWORK_PORT_SCHEMES)


def looks_like_port(name: str) -> bool:
    return (name.startswith("/dev/") or name.upper().startswith("COM")
            or is_network_port(name))


def looks_like_host(name: str) -> bool:
    """Строка похожа на адрес узла в сети (IPv4/FQDN), а не на имя/порт.

    Прямое указание адреса: `fleet reboot 192.168.2.1` и т.п. Имя без точки
    ('air1') хостом не считается — оно должно быть в реестре.
    """
    if not name or looks_like_port(name) or "/" in name or "\\" in name:
        return False
    if name == "localhost":
        return True
    hostpart, sep, port = name.rpartition(":")
    if sep and port.isdigit():
        name = hostpart      # адрес с портом: 192.168.2.1:8080
    if "." not in name:
        return False
    return all(part and all(c.isalnum() or c in "-_" for c in part)
               for part in name.split("."))


def resolve_node(name: str, registry: dict[str, NodeDef] | None = None) -> str:
    """Имя узла или путь порта -> путь порта."""
    if looks_like_port(name):
        return name
    registry = registry if registry is not None else load_registry()
    if name in registry:
        port = registry[name].port
        if not port:
            raise NodeError(f"узел {name!r} сетевой (host={registry[name].host}), "
                            "serial-порт не задан")
        return port
    known = ", ".join(sorted(registry)) or "(реестр пуст: tools/fleet/nodes.csv)"
    raise NodeError(f"неизвестный узел {name!r}; известные: {known}")


def resolve_target(name: str, registry: dict[str, NodeDef] | None = None) -> NodeDef:
    """Имя/порт/адрес -> полное описание узла (порт и/или host).

    Строки, не найденные в реестре и не похожие на порт, считаются адресами
    узла в сети (fleet reboot 192.168.2.1 и т.п.).
    """
    registry = registry if registry is not None else load_registry()
    if name in registry:
        return registry[name]
    if looks_like_port(name):
        return NodeDef(name=name, port=name)
    if looks_like_host(name):
        return NodeDef(name=name, host=name)
    known = ", ".join(sorted(registry)) or "(реестр пуст: tools/fleet/nodes.csv)"
    raise NodeError(f"неизвестный узел {name!r}; известные: {known}")


def resolve_host(name: str, registry: dict[str, NodeDef] | None = None,
                 explicit: str | None = None) -> str:
    """Адрес HTTP API узла: --http HOST > колонка host реестра > сама строка."""
    if explicit:
        return explicit
    target = resolve_target(name, registry)
    if target.host:
        return target.host
    raise NodeError(f"узел {name!r}: адрес HTTP API неизвестен — задайте host "
                    "в nodes.csv или укажите --http HOST")


def all_nodes(registry: dict[str, NodeDef] | None = None) -> list[NodeDef]:
    """Все узлы реестра; пустой список — реестра нет (нужен --all по портам)."""
    registry = registry if registry is not None else load_registry()
    return list(registry.values())
