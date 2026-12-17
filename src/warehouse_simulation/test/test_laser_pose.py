"""独立验证激光坐标、时间戳和里程计方向，不依赖运行中的 Gazebo."""
import math
from pathlib import Path
import sys
import unittest

from nav_msgs.msg import Odometry
import numpy as np
from sensor_msgs.msg import LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from laser_pose import LaserPose, laser_points  # noqa: E402


class LaserTest(unittest.TestCase):
    def test_forward_offset_and_body_filter(self):
        scan = LaserScan()
        scan.range_min, scan.range_max = 0.05, 25.0
        scan.ranges = [0.07, 0.30, float('inf'), float('nan')]
        np.testing.assert_allclose(laser_points(scan), [[0.502, 0.0]], atol=1e-6)

    def test_odometry_and_sensor_expiry(self):
        local = LaserPose([1.0, 2.0, math.pi / 2], np.zeros((10, 2)))
        wheel = Odometry()
        wheel.pose.pose.orientation.w = 1.0
        wheel.header.stamp.sec = 1
        local.odom(wheel)
        wheel.header.stamp.sec = 2
        wheel.pose.pose.position.x = 0.5
        local.odom(wheel)
        np.testing.assert_allclose(local.pose, [1.0, 2.5, math.pi / 2])
        self.assertFalse(local.ready(2.0))
        local.scan_time = local.match_time = 2.0
        self.assertTrue(local.ready(2.1))
        self.assertFalse(local.ready(2.4))
        local.scan_time = local.odom_time = 2.7
        self.assertFalse(local.ready(2.7))


if __name__ == '__main__':
    unittest.main()
