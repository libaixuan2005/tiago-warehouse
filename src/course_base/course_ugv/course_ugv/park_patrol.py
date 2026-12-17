#!/usr/bin/env python3
"""园区自主巡检决策节点（AI 系统核心）——有限状态机 + 目标上报。

状态机：
  PATROL -> 依次前往航点（Nav2 目标）
         -> 检测到目标 -> REACT（暂停 + 上报）-> 回到 PATROL
  全部圈数走完 -> RETURN（返回起始航点）-> DONE

展示「感知 -> 决策 -> 规划/控制」的 ROS 2 系统集成：
  - 感知：订阅 /detections（来自 perception 节点）
  - 规划/控制：nav2_simple_commander.BasicNavigator 下发 Nav2 目标
  - 决策：本文件的有限状态机
  - 上报：向 report_topic 发布 JSON（类别 + 置信度 + 机器人位姿 + 时间戳 + 进度）

任务参数全部外置到 config/park_patrol.yaml，见该文件中的注释。

用法：
  ros2 launch course_ugv park_patrol.launch.py
"""

import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

STATE_PATROL = 'PATROL'
STATE_REACT = 'REACT'
STATE_RETURN = 'RETURN'
STATE_DONE = 'DONE'

SPIN_TIMEOUT = 0.2


class ParkPatrol:
    """用 BasicNavigator 自身作为节点：订阅检测与位姿，驱动状态机。"""

    def __init__(self):
        self.nav = BasicNavigator('park_patrol')
        self.log = self.nav.get_logger()

        # 与仿真时钟对齐：否则航点时间戳与 Nav2 的 TF 时间不一致，容易报 TF 超时
        try:
            from rclpy.parameter import Parameter
            self.nav.set_parameters(
                [Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        except Exception as exc:  # noqa: BLE001
            self.log.warn(f'设置 use_sim_time 失败（不影响非仿真场景）：{exc}')

        # ---- 任务参数（外置，见 config/park_patrol.yaml）----
        self.nav.declare_parameter('waypoints', [0.0, 0.0, 0.0])
        self.nav.declare_parameter('loops', 1)
        self.nav.declare_parameter('react_seconds', 3.0)
        self.nav.declare_parameter('target_classes', [''])
        self.nav.declare_parameter('report_topic', '/report')
        self.nav.declare_parameter('return_home', True)
        self.nav.declare_parameter('waypoint_timeout', 90.0)

        raw = [float(v) for v in self.nav.get_parameter('waypoints').value]
        if len(raw) < 3 or len(raw) % 3 != 0:
            self.log.error('waypoints 必须是 3 的倍数个（x, y, yaw 循环），已回退为单航点 (0,0,0)')
            raw = [0.0, 0.0, 0.0]
        self.waypoints = [(raw[i], raw[i + 1], raw[i + 2]) for i in range(0, len(raw), 3)]

        self.loops = int(self.nav.get_parameter('loops').value)
        self.react_seconds = float(self.nav.get_parameter('react_seconds').value)
        classes = [str(c) for c in self.nav.get_parameter('target_classes').value if str(c)]
        self.target_classes = set(classes)
        self.report_topic = str(self.nav.get_parameter('report_topic').value)
        self.return_home = bool(self.nav.get_parameter('return_home').value)
        self.waypoint_timeout = float(self.nav.get_parameter('waypoint_timeout').value)

        # ---- 运行状态 ----
        self.state = STATE_PATROL
        self.detected = False
        self.last_detection = []
        self.robot_pose = None
        self.loop_index = 0
        self.wp_index = 0
        self.report_count = 0
        self.skipped_waypoints = 0

        # ---- 话题 ----
        self.report_pub = self.nav.create_publisher(String, self.report_topic, 10)
        self.nav.create_subscription(Detection2DArray, '/detections', self._on_detect, 10)
        self.nav.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)

        self.log.info(
            f'任务配置：{len(self.waypoints)} 个航点 × {self.loops if self.loops > 0 else "∞"} 圈；'
            f'反应类别={sorted(self.target_classes) if self.target_classes else "全部"}；'
            f'上报话题={self.report_topic}；返航={self.return_home}')
        self.log.info('等待 Nav2 激活（请在 RViz 中先用 2D Pose Estimate 定初始位姿）...')
        self.nav.waitUntilNav2Active()
        if self.return_home:
            self.log.info(f'返航目标航点 (map)：{self.waypoints[0]}')

    # ------------------------------------------------------------------ 回调
    def _on_amcl(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose
        yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
        self.robot_pose = (p.position.x, p.position.y, yaw)

    def _on_detect(self, msg: Detection2DArray):
        if self.state == STATE_DONE:
            return
        hits = []
        for d in msg.detections:
            if not d.results:
                continue
            hyp = d.results[0].hypothesis
            name = str(hyp.class_id)
            if self.target_classes and name not in self.target_classes:
                continue
            hits.append((name, float(hyp.score)))
        if hits and not self.detected:
            self.detected = True
            self.last_detection = hits
            names = sorted({h[0] for h in hits})
            self.log.info(f'检测到目标: {names}')

    # ------------------------------------------------------------------ 工具
    def _make_goal(self, x, y, yaw):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.nav.get_clock().now().to_msg()
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def _publish_report(self):
        pose = self.robot_pose if self.robot_pose else (float('nan'), float('nan'), float('nan'))
        payload = {
            'stamp': round(time.time(), 3),
            'classes': [h[0] for h in self.last_detection],
            'scores': [round(h[1], 3) for h in self.last_detection],
            'robot_x': round(pose[0], 3),
            'robot_y': round(pose[1], 3),
            'robot_yaw': round(pose[2], 3),
            'loop': self.loop_index,
            'waypoint_index': self.wp_index,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.report_pub.publish(msg)
        self.report_count += 1
        self.log.info(f'[REPORT] {msg.data}')

    # ------------------------------------------------------------ 状态机行为
    def _goto_waypoint(self, x, y, yaw):
        """前往单个航点；期间若检测到目标则中断并返回 'react'，否则返回 'done'/'timeout'。"""
        self.nav.goToPose(self._make_goal(x, y, yaw))
        deadline = time.time() + self.waypoint_timeout
        while not self.nav.isTaskComplete():
            rclpy.spin_once(self.nav, timeout_sec=SPIN_TIMEOUT)
            if self.detected:
                self.nav.cancelTask()
                return 'react'
            if time.time() > deadline:
                self.nav.cancelTask()
                return 'timeout'
        if self.nav.isTaskComplete():
            result = self.nav.getResult()
            return 'done' if result == TaskResult.SUCCEEDED else 'failed'
        return 'failed'

    def _react(self):
        self.log.info(f'[REACT] 暂停 {self.react_seconds}s 并上报')
        self._publish_report()
        deadline = time.time() + self.react_seconds
        while time.time() < deadline:
            rclpy.spin_once(self.nav, timeout_sec=SPIN_TIMEOUT)
        self.detected = False
        self.last_detection = []
        self.state = STATE_PATROL

    def run(self):
        total_loops = self.loops if self.loops > 0 else None
        loop = 0
        while rclpy.ok() and (total_loops is None or loop < total_loops):
            self.loop_index = loop
            for idx, (x, y, yaw) in enumerate(self.waypoints):
                self.wp_index = idx
                self.state = STATE_PATROL
                laps = f'{loop + 1}/{total_loops}' if total_loops else f'{loop + 1}'
                self.log.info(
                    f'[PATROL] 第 {laps} 圈 · 前往航点 {idx + 1}/{len(self.waypoints)} '
                    f'({x:.1f}, {y:.1f}, {yaw:.2f})')
                outcome = self._goto_waypoint(x, y, yaw)
                if outcome == 'react':
                    self._react()
                elif outcome == 'timeout':
                    self.skipped_waypoints += 1
                    self.log.warn(f'[PATROL] 航点 {idx + 1} 超时（>{self.waypoint_timeout:.0f}s），跳过')
                elif outcome == 'failed':
                    self.skipped_waypoints += 1
                    self.log.warn(f'[PATROL] 航点 {idx + 1} 未到达（Nav2 返回失败），跳过')
            loop += 1

        if self.return_home:
            self.state = STATE_RETURN
            self.log.info('[RETURN] 巡逻结束，返回起始航点')
            self._goto_waypoint(*self.waypoints[0])

        self.state = STATE_DONE
        self.log.info(
            f'[DONE] 任务完成：巡逻 {loop} 圈，上报 {self.report_count} 次，'
            f'跳过航点 {self.skipped_waypoints} 个')

    def shutdown(self):
        try:
            self.nav.destroy_node()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = ParkPatrol()
    try:
        node.run()
    except KeyboardInterrupt:
        node.log.info('收到中断，退出')
    finally:
        node.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
