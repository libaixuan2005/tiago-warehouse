"""在 ROS 工作空间环境中运行，无需启动 Gazebo."""

import math
from pathlib import Path
import sys
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
from warehouse_map import WarehouseMap  # noqa: E402


class WarehouseMapTest(unittest.TestCase):
    start = (-2.2, 0.0)

    @classmethod
    def setUpClass(cls):
        cls.warehouse = WarehouseMap(PACKAGE)

    def test_cross_aisle(self):
        planner = self.warehouse.planner
        goal = self.warehouse.goals['shelf5']
        self.assertLess(math.dist(goal, (3.4, 1.8, 0.0)), 1e-6)
        self.assertLess(math.dist(self.warehouse.goals['B'], (-4.58, 0, 0)), 1e-6)
        self.assertTrue(planner.free(0.6, 0.0))
        self.assertFalse(planner.free(2.0, 1.8))
        self.assertFalse(planner.line_free(self.start, goal[:2]))

    def test_safe_docking(self):
        stations = [f'shelf{i}' for i in range(1, 7)] + ['A', 'B', 'C']
        for name in stations:
            with self.subTest(station=name):
                goal = self.warehouse.goals[name]
                path = self.warehouse.route(self.start, goal)
                self.assertEqual(tuple(path[0]), self.start)
                self.assertEqual(tuple(path[-1]), tuple(goal[:2]))
                for a, b in zip(path, path[1:]):
                    self.assertTrue(self.warehouse.planner.line_free(a, b), (a, b))
                self.assertAlmostEqual(path[-2][1], goal[1])
                self.assertLess(path[-2][0], goal[0])
                self.assertAlmostEqual(goal[2], 0.0)


if __name__ == '__main__':
    unittest.main()
