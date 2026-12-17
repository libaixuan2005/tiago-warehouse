"""验证三车订单、货位和抓取插件."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
from delivery_scene import build_fleet_world, parse_orders  # noqa: E402


class FleetSceneTest(unittest.TestCase):
    orders = 'shelf1:C,shelf2:A,shelf5:B'

    def test_orders(self):
        self.assertEqual(list(parse_orders(self.orders).items()),
                         [('shelf1', 'C'), ('shelf2', 'A'), ('shelf5', 'B')])
        for invalid in ('shelf1:C', 'shelf1:C,shelf1:B,shelf3:A', 'shelf1:B,shelf2:B,shelf3:C',
                        'shelf7:A,shelf2:B,shelf3:C', 'shelf1:A,shelf2:B,shelf3:D'):
            with self.subTest(orders=invalid), self.assertRaises(ValueError):
                parse_orders(invalid)

    def test_fleet_inventory(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / 'fleet.world'
            build_fleet_world(PACKAGE, output, self.orders, '42')
            first = output.read_bytes()
            build_fleet_world(PACKAGE, output, self.orders, '42')
            self.assertEqual(output.read_bytes(), first)
            with self.assertRaises(ValueError):
                build_fleet_world(PACKAGE, output, self.orders, 'empty')
        world = ET.fromstring(first).find('world')
        grasp = world.find("plugin[@name='warehouse_grasp']")
        self.assertEqual(grasp.findtext('robots'), 'robot1,robot2,robot3')
        names = [m.get('name') for m in world.findall('model')]
        self.assertCountEqual([n for n in names if n.startswith('stock_')],
                              ['stock_shelf1', 'stock_shelf2', 'stock_shelf5'])
        offsets = set()
        for shelf in parse_orders(self.orders):
            raw = world.findtext(f"include[name='{shelf}']/pose")
            sx, sy = map(float, raw.split()[:2])
            model = world.find(f"model[@name='stock_{shelf}']")
            self.assertEqual(model.findtext('static'), 'false')
            x, y, z = map(float, model.findtext('pose').split()[:3])
            self.assertTrue(-0.328 <= x - sx <= -0.278)
            self.assertTrue(abs(y - sy) <= 0.12)
            self.assertAlmostEqual(z, 0.783)
            offsets.add((round(x - sx, 5), round(y - sy, 5)))
        self.assertEqual(len(offsets), 3)
