"""Тесты таблицы маршрутов blimpnet v1 (next-hop). Сценарии 1:1 с
tests/test_net_route.cpp (route_table_learn_and_select).
"""

import unittest

from tools.blimpnet.route import MAX_COST, MAX_ROUTES, RouteTable


class TestRouteTable(unittest.TestCase):
    def test_learn_and_select(self):
        t = RouteTable()
        self.assertIsNone(t.next_hop(3))  # пусто

        # Прямой сосед и маршрут через него.
        self.assertTrue(t.learn(2, 2, 1))
        self.assertTrue(t.learn(3, 2, 2))
        self.assertEqual(t.next_hop(3), (2, 2))
        self.assertEqual(t.count(), 2)

        # Второй кандидат (та же стоимость): выбор детерминирован (меньший id).
        self.assertTrue(t.learn(3, 4, 2))
        self.assertEqual(t.next_hop(3), (2, 2))

        # Ухудшение через того же next_hop — стоимость обновляется.
        self.assertTrue(t.learn(3, 2, 3))
        self.assertEqual(t.next_hop(3), (4, 2))

        # Потеря соседа 4: пересчёт на кандидата через 2.
        t.invalidate_neighbor(4)
        self.assertEqual(t.next_hop(3), (2, 3))

        # Потеря соседа 2: маршрута нет -> flood-fallback на вызывающей стороне.
        t.invalidate_neighbor(2)
        self.assertIsNone(t.next_hop(3))
        self.assertEqual(t.count(), 0)

    def test_poison_removes_route(self):
        t = RouteTable()
        self.assertTrue(t.learn(5, 2, 1))
        self.assertTrue(t.learn(5, 2, MAX_COST))  # «яд»
        self.assertIsNone(t.next_hop(5))

    def test_base_node_id_and_slot_reuse(self):
        # 0x0000 (kNodeBase, база) — легальный адрес: маршруты к базе и
        # через базу учатся как любые другие (1:1 с tests/test_net_route.cpp).
        t = RouteTable()
        self.assertTrue(t.learn(0, 0, 1))   # прямой сосед — база
        self.assertTrue(t.learn(3, 0, 2))   # к 3 через базу (next_hop = 0)
        self.assertEqual(t.next_hop(0), (0, 1))
        self.assertEqual(t.next_hop(3), (0, 2))

        # Слоты переиспользуются после invalidate_neighbor (1:1 с C++).
        full = RouteTable()
        for i in range(1, MAX_ROUTES + 1):
            self.assertTrue(full.learn(i, i, 1))
        self.assertFalse(full.learn(100, 100, 1))  # таблица полна
        full.invalidate_neighbor(5)
        self.assertTrue(full.learn(100, 100, 1))   # слот переиспользован

    def test_rejects_bad_args(self):
        t = RouteTable()
        # Только broadcast-адреса и нулевая стоимость — «мимо аргументы».
        self.assertFalse(t.learn(0xFFFF, 2, 1))
        self.assertFalse(t.learn(3, 0xFFFF, 1))
        self.assertFalse(t.learn(3, 2, 0))

    def test_route_dump(self):
        t = RouteTable()
        t.learn(2, 2, 1)
        t.learn(3, 2, 2)
        self.assertEqual(t.route(0), (2, 2, 1))
        self.assertEqual(t.route(1), (3, 2, 2))
        self.assertIsNone(t.route(2))


if __name__ == "__main__":
    unittest.main()
