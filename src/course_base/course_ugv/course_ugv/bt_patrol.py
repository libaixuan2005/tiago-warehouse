#!/usr/bin/env python3
"""行为树示例（扩展用）：用 py_trees 表达巡逻决策。

说明：
  lab06 主线使用 patrol_system.py（有限状态机）以保证开箱即跑。
  本文件演示如何用行为树（BehaviorTree）组织同样的逻辑，作为"AI 系统决策层"
  的进阶范式，学生可在此基础上扩展（条件节点查检测、动作节点发 Nav2 目标）。

依赖：py_trees, nav2_simple_commander
"""
import rclpy
import py_trees
import py_trees.common
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.commander import BasicNavigator


def make_goal(x, y, yaw):
    import math
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.header.stamp = rclpy.time.Time().to_msg()
    goal.pose.position.x = x
    goal.pose.position.y = y
    goal.pose.orientation.z = math.sin(yaw / 2.0)
    goal.pose.orientation.w = math.cos(yaw / 2.0)
    return goal


class GoToWaypoint(py_trees.behaviour.Behaviour):
    def __init__(self, name, navigator, pose):
        super().__init__(name)
        self.nav = navigator
        self.pose = pose

    def update(self):
        self.nav.goToPose(self.pose)
        # 简化：发出目标即视为 SUCCESS；真实实现应在 tick 中轮询 isTaskComplete
        return py_trees.common.Status.SUCCESS


def main(args=None):
    rclpy.init(args=args)
    nav = BasicNavigator('bt_patrol')
    nav.waitUntilNav2Active()

    wps = [make_goal(1.5, 0.0, 0.0),
           make_goal(1.5, 1.5, 1.57),
           make_goal(0.0, 1.5, 3.14)]
    root = py_trees.composites.Sequence(
        name='Patrol',
        children=[GoToWaypoint(f'wp{i+1}', nav, p) for i, p in enumerate(wps)])
    tree = py_trees.trees.BehaviourTree(root)
    tree.setup()

    try:
        while rclpy.ok():
            tree.tick()
            rclpy.spin_once(nav, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
