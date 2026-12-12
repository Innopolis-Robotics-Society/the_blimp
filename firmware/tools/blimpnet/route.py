"""blimpnet: таблица маршрутов и выбор next-hop (v1) — зеркало net_route.hpp.

Модель 1:1 с C++ ядром: distance-vector поверх HELLO (рекламация прямых
маршрутов), до 2 кандидатов на маршрут, потеря соседа -> пересчёт на
резервного кандидата (или flood-fallback). Спецификация: docs/p2p-network.md.
"""

from __future__ import annotations

from dataclasses import dataclass, field

# 1:1 с src/core/net/net_route.hpp.
MAX_ROUTES = 16
CANDIDATES = 2
MAX_COST = 15  # дальше — «недостижимо» (яд)


@dataclass
class RouteCandidate:
    next_hop: int = 0
    cost: int = 0
    used: bool = False


@dataclass
class _RouteEntry:
    dst: int = 0
    used: bool = False
    cand: list[RouteCandidate] = field(
        default_factory=lambda: [RouteCandidate() for _ in range(CANDIDATES)])


class RouteTable:
    """Таблица маршрутов: learn / next_hop / invalidate_neighbor.

    Сценарии 1:1 с tests/test_net_route.cpp (route_table_learn_and_select).
    """

    def __init__(self) -> None:
        self._entries: list[_RouteEntry] = []

    def learn(self, dst: int, via: int, cost: int) -> bool:
        """Учит маршрут dst через via за cost хопов (dst==via, cost=1 —
        прямой сосед). 0x0000 (kNodeBase, база/земля) — ЛЕГАЛЬНЫЙ адрес:
        маршруты к базе и через базу учатся как любые другие.
        cost >= MAX_COST — «яд»: маршрут через via отбрасывается.
        """
        if dst == 0xFFFF or via == 0xFFFF or cost == 0:
            return False
        if cost >= MAX_COST:
            self._invalidate_pair(dst, via)
            return True
        entry = self._find(dst)
        if entry is None:
            entry = self._alloc(dst)
            if entry is None:
                return False
        for c in entry.cand:
            if c.used and c.next_hop == via:
                c.cost = cost
                return True
        for c in entry.cand:
            if not c.used:
                c.used = True
                c.next_hop = via
                c.cost = cost
                return True
        worst = max(entry.cand, key=lambda c: c.cost)
        if cost >= worst.cost:
            return False
        worst.next_hop = via
        worst.cost = cost
        return True

    def next_hop(self, dst: int) -> tuple[int, int] | None:
        """Лучший маршрут (next_hop, cost); None — нет маршрута (flood).

        Минимальная стоимость, при равенстве — меньший node id (детерминизм).
        """
        entry = self._find(dst)
        if entry is None:
            return None
        used = [c for c in entry.cand if c.used]
        if not used:
            return None
        best = min(used, key=lambda c: (c.cost, c.next_hop))
        return best.next_hop, best.cost

    def invalidate_neighbor(self, neighbor: int) -> None:
        """Потеря соседа: маршруты через него отбрасываются (пересчёт)."""
        for entry in self._entries:
            if not entry.used:
                continue
            for c in entry.cand:
                if c.used and c.next_hop == neighbor:
                    c.used = False
                    c.cost = 0
            if not any(c.used for c in entry.cand):
                entry.used = False

    def route(self, index: int) -> tuple[int, int, int] | None:
        """Маршрут index 0..count()-1 как (dst, next_hop, cost) — лучший
        кандидат (для HELLO-рекламации/отладки)."""
        n = 0
        for entry in self._entries:
            if not entry.used:
                continue
            if n == index:
                best = self.next_hop(entry.dst)
                return (entry.dst, best[0], best[1]) if best else None
            n += 1
        return None

    def count(self) -> int:
        return sum(1 for e in self._entries if e.used)

    def clear(self) -> None:
        self._entries.clear()

    # ==================== Внутренняя кухня (1:1 с C++) ====================

    def _find(self, dst: int) -> _RouteEntry | None:
        for entry in self._entries:
            if entry.used and entry.dst == dst:
                return entry
        return None

    def _alloc(self, dst: int) -> _RouteEntry | None:
        # Слоты переиспользуются (1:1 с C++): освободившаяся запись
        # (invalidate_neighbor / яд) отдаётся новому маршруту.
        for entry in self._entries:
            if not entry.used:
                entry.dst = dst
                entry.used = True
                entry.cand = [RouteCandidate() for _ in range(CANDIDATES)]
                return entry
        if len(self._entries) >= MAX_ROUTES:
            return None
        entry = _RouteEntry(dst=dst, used=True)
        self._entries.append(entry)
        return entry

    def _invalidate_pair(self, dst: int, via: int) -> None:
        entry = self._find(dst)
        if entry is None:
            return
        for c in entry.cand:
            if c.used and c.next_hop == via:
                c.used = False
                c.cost = 0
        if not any(c.used for c in entry.cand):
            entry.used = False
