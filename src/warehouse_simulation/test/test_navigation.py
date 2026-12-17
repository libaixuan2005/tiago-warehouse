"""用仿真中遇到的误差和障碍距离，验证控制指令."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from navigate import Navigation  # noqa: E402
from local_control import rule_angular, rule_linear  # noqa: E402


class ControlTest(unittest.TestCase):
    def setUp(self):
        # 直接驱动一个控制周期，无需发布真实话题。
        node = self.node = Mock()
        node.get_clock().now().to_msg.return_value = Time()
        node.now.return_value = 10.0
        node.local.ready.return_value = True
        node.local.stopped = False
        node.local.front = float('inf')
        node.started = 1.0
        node.blocked_since = None
        node.aligning = False
        node.target = 'home'
        node.goal = [0.0, 0.0, 0.0]
        node.index = 1
        node.path = [(-2.0, 0.0), (0.0, 0.0)]
        node.fleet = False
        node.linear_speed = rule_linear
        node.angular_speed = rule_angular

    def step(self, x, yaw=0.0):
        self.node.local.pose = x, 0.0, yaw
        Navigation.tick(self.node)
        return self.node.velocity.publish.call_args.args[0]

    def test_turn_at_home(self):
        self.step(-0.02, 1.0)
        self.assertTrue(self.node.aligning)
        # 转向时侧滑了 1.8 cm，不能又切回前进。
        cmd = self.step(-0.038, 0.1)
        self.assertLessEqual(cmd.angular.z, -0.30)
        self.assertEqual(cmd.linear.x, 0.0)
        self.step(-0.038)
        self.node.finish.assert_not_called()
        self.node.local.stopped = True
        self.step(-0.038)
        self.assertEqual(self.node.finish.call_args.args[0], 'ARRIVED')

    def test_pause_and_resume(self):
        self.node.local.front = 0.55
        self.assertEqual(self.step(-1.0), Twist())
        self.node.local.front = 2.0
        self.assertGreater(self.step(-1.0).linear.x, 0.0)
        self.node.local.ready.return_value = False
        self.assertEqual(self.step(-1.0), Twist())

    def test_persistent_obstacle(self):
        self.node.local.front = 0.55
        self.step(-1.0)
        self.node.now.return_value += 13.0
        self.assertEqual(self.step(-1.0), Twist())
        self.assertEqual(self.node.finish.call_args.args[0], 'FAILED')

    def test_fleet_lease_expires_without_releasing_route(self):
        self.node.fleet = True
        self.node.permitted_until = 9.5
        self.assertEqual(self.step(-1.0), Twist())
        self.node.finish.assert_not_called()
        self.assertEqual(self.node.report.call_args.args[0], 'LINK_WAIT')
        self.node.local.stopped = True
        self.assertEqual(self.step(-1.0), Twist())
        self.assertEqual(self.node.report.call_args.args[0], 'LINK_STOPPED')
        self.node.permitted_until = 10.5
        self.assertGreater(self.step(-1.0).linear.x, 0.0)


if __name__ == '__main__':
    unittest.main()
