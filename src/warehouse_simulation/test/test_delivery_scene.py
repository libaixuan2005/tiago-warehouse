"""验证搬运地图的货位和 Gazebo 插件."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
from delivery_scene import build_world, cargo_position  # noqa: E402


class DeliverySceneTest(unittest.TestCase):
    def test_box_and_plugins(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / 'delivery.world'
            build_world(PACKAGE, output, 'shelf3')
            world = ET.parse(output).find('world')
        boxes = world.findall("model[@name='stock_box']")
        self.assertEqual(len(boxes), 1)
        for name in ('A_deck', 'B_deck', 'C_deck', 'wall_warehouse'):
            self.assertIsNotNone(world.find(f"model[@name='{name}']"))
        self.assertEqual(boxes[0].findtext('static'), 'false')
        pose = list(map(float, boxes[0].findtext('pose').split()))
        for actual, expected in zip(pose[:3], [-1.09, 1.8, 0.783]):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(cargo_position((-3.6, 0)), [-3.89, 0, 0.78])
        grasp = world.find("plugin[@filename='libwarehouse_grasp_plugin.so']")
        self.assertEqual(grasp.findtext('robots'), 'robot1')
        state = world.find("plugin[@filename='libgazebo_ros_state.so']")
        self.assertEqual(state.findtext('ros/namespace'), '/warehouse_sim')

    def test_invalid_source(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / 'delivery.world'
            with self.assertRaises(ValueError):
                build_world(PACKAGE, output, 'packing_B')
            self.assertFalse(output.exists())

    def test_seeded_box(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / 'vision.world'

            def pose(seed):
                build_world(PACKAGE, output, 'shelf3', seed=seed)
                raw = ET.parse(output).findtext("world/model[@name='stock_box']/pose")
                return list(map(float, raw.split()[:3]))

            self.assertEqual(pose('42'), pose(42))
            self.assertNotEqual(pose('42'), pose('17'))
            for seed in ('random', '0', '17', '42', '-1'):
                x, y, z = pose(seed)
                self.assertTrue(-0.038 <= x + 1.09 <= 0.012)
                self.assertTrue(-0.12 <= y - 1.8 <= 0.12)
                self.assertAlmostEqual(z, 0.783)
            with self.assertRaises(ValueError):
                pose('oops')

    def test_empty_shelf_keeps_plugins(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / 'vision.world'
            build_world(PACKAGE, output, 'shelf3', seed='empty')
            world = ET.parse(output).find('world')
        self.assertIsNone(world.find("model[@name='stock_box']"))
        self.assertIsNotNone(world.find("plugin[@name='warehouse_grasp']"))
        self.assertIsNotNone(world.find("plugin[@name='warehouse_state']"))
