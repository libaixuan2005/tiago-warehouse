"""用俯视相机的合成深度图检查纸箱定位和拒抓条件."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from box_vision import estimate_center  # noqa: E402


class BoxVisionTest(unittest.TestCase):
    def setUp(self):
        # 相机朝下，图像行号增大对应地图 Y 减小。箱顶每像素覆盖 2 mm。
        self.k = [300., 0., 80., 0., 300., 80., 0., 0., 1.]
        self.rotation = np.diag([1., -1., -1.])
        self.translation = np.array([-1.09, 1.80, 1.42])
        self.depth = np.full((160, 160), 0.68, dtype=np.float32)
        self.bbox = [52, 24, 89, 61]

    def estimate(self, shelf=(-0.8, 1.8)):
        return estimate_center(self.depth, self.k, self.rotation, self.translation,
                               self.bbox, shelf)

    def test_offset_box(self):
        # 箱顶中心在像素 (70, 42)，检测框内还留有一圈台面。
        self.depth[27:58, 55:86] = 0.60
        np.testing.assert_allclose(self.estimate(), [-1.11, 1.876, 0.78], atol=0.004)

    def test_empty_shelf_and_invalid_depth(self):
        for value in (0.68, 0., np.nan, np.inf):
            with self.subTest(depth=value), self.assertRaises(ValueError):
                self.depth.fill(value)
                self.estimate()

    def test_wrong_shelf(self):
        self.depth[27:58, 55:86] = 0.60
        with self.assertRaises(ValueError):
            self.estimate(shelf=(2.0, 1.8))
