#!/usr/bin/env python3
"""Lab12: configurable PATROL/REACT FSM, filtered detections and map-frame reports."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray


def select_targets(message, allowed, minimum_score):
    """Highest valid score per allowed class; empty whitelist accepts all classes."""
    hits = {}
    for detection in message.detections:
        for result in detection.results:
            item = result.hypothesis
            name, score = str(item.class_id), float(item.score)
            if (not name or (allowed and name not in allowed)
                    or not math.isfinite(score) or not minimum_score <= score <= 1.):
                continue
            hits[name] = max(hits.get(name, 0.), score)
    return sorted(hits.items())


class PatrolFSM(BasicNavigator):
    def __init__(self, node_name='patrol_system'):
        super().__init__(node_name)
        descriptor = ParameterDescriptor(read_only=True, dynamic_typing=True)
        defaults = {
            'waypoints': [], 'loops': 1, 'react_seconds': 3.,
            'target_classes': ['stop sign'], 'min_score': .5,
            'report_topic': '/report', 'waypoint_timeout': 90.,
            'detection_max_age': 1., 'rearm_after': 3., 'report_cooldown': 8.,
            'initialize_pose': False, 'initial_pose': [-2., -.5, 0.],
            'global_frame': 'map', 'robot_frame': 'base_footprint',
            'keep_alive': True,
            'startup_timeout': 120.,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value, descriptor)
        self.config = {name: self.get_parameter(name).value for name in defaults}
        flat = self.config['waypoints']
        if (not isinstance(flat, (list, tuple)) or not flat or len(flat) % 3
                or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in flat)):
            raise ValueError('请在 YAML 中配置 waypoints：[x,y,yaw,...]，长度为 3 的倍数。')
        self.waypoints = [tuple(float(v) for v in flat[i:i+3]) for i in range(0, len(flat), 3)]
        if not isinstance(self.config['loops'], int) or self.config['loops'] < 0:
            raise ValueError('loops 必须是非负整数，0 表示持续巡逻。')
        for name in ['waypoint_timeout', 'detection_max_age', 'rearm_after', 'report_cooldown', 'startup_timeout']:
            if not math.isfinite(self.config[name]) or self.config[name] <= 0:
                raise ValueError(f'{name} 必须为正有限数。')
        if not math.isfinite(self.config['react_seconds']) or self.config['react_seconds'] < 0:
            raise ValueError('react_seconds 必须为非负有限数。')
        if not 0 <= self.config['min_score'] <= 1:
            raise ValueError('min_score 必须位于 [0,1]。')
        if not isinstance(self.config['target_classes'], (list, tuple)):
            raise ValueError('target_classes 必须为类别字符串列表。')
        self.allowed = {name for name in self.config['target_classes'] if isinstance(name, str) and name}
        pose = self.config['initial_pose']
        if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
            raise ValueError('initial_pose 必须是三个有限数 [x,y,yaw]。')
        self.state, self.index, self.lap = 'WAIT_NAV', 0, 0
        self.pending = None
        self.armed = True
        self.last_seen = -math.inf
        self.last_report = -math.inf
        self.report_count = 0
        self.completed_goals, self.failed_goals = 0, 0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        durable = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.report_pub = self.create_publisher(String, self.config['report_topic'], durable)
        self.state_pub = self.create_publisher(String, '/patrol_state', durable)
        self.detection_sub = self.create_subscription(Detection2DArray, '/detections', self._on_detect, 10)
        self.get_logger().info(
            f'配置：{len(self.waypoints)} 个航点，{self.config["loops"] or "无限"} 圈，'
            f'反应类别={sorted(self.allowed) or "全部"}，上报={self.config["report_topic"]}')

    def _event(self, event, **extra):
        payload = {'event': event, 'state': self.state, 'waypoint_index': self.index,
                   'loop': self.lap, 'stamp': self.get_clock().now().nanoseconds/1e9,
                   'reports': self.report_count, 'completed_goals': self.completed_goals,
                   'failed_goals': self.failed_goals, **extra}
        self.state_pub.publish(String(data=json.dumps(payload, ensure_ascii=False, allow_nan=False)))

    def _on_detect(self, message):
        if self.state not in ['PATROL', 'REACT']:
            return
        age = (self.get_clock().now().nanoseconds
               - message.header.stamp.sec*10**9-message.header.stamp.nanosec)/1e9
        if age < -.2 or age > self.config['detection_max_age']:
            self.get_logger().warning('忽略过期或时钟不一致的检测消息。', throttle_duration_sec=5.)
            return
        now = time.monotonic()
        hits = select_targets(message, self.allowed, self.config['min_score'])
        if not self.armed and (now-self.last_seen >= self.config['rearm_after']
                               and now-self.last_report >= self.config['report_cooldown']):
            self.armed = True
        if hits:
            self.last_seen = now
            if self.state == 'PATROL' and self.armed and self.pending is None:
                self.pending = {'hits': hits, 'source_stamp': [message.header.stamp.sec, message.header.stamp.nanosec]}
                self.get_logger().info(f'检测到白名单目标：{[h[0] for h in hits]}')
        elif message.detections:
            self.get_logger().info('检测到其他类别，保持巡逻。', throttle_duration_sec=5.)

    def _make_goal(self, x, y, yaw):
        goal = PoseStamped()
        goal.header.frame_id = self.config['global_frame']
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = float(x), float(y)
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return goal

    def _robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.config['global_frame'], self.config['robot_frame'], rclpy.time.Time())
        except TransformException:
            return None
        stamp = transform.header.stamp.sec*10**9+transform.header.stamp.nanosec
        if abs((self.get_clock().now().nanoseconds-stamp)/1e9) > 2.:
            return None
        position, rotation = transform.transform.translation, transform.transform.rotation
        pose = (position.x, position.y, 2*math.atan2(rotation.z, rotation.w))
        return pose if all(math.isfinite(v) for v in pose) else None

    def _cancel_navigation(self):
        self.cancelTask()
        deadline = time.monotonic()+8.
        while rclpy.ok() and not self.isTaskComplete():
            rclpy.spin_once(self, timeout_sec=.05)
            if time.monotonic() > deadline:
                raise RuntimeError('Nav2 取消后未结束，停止下发新目标。')

    def _react(self):
        detected, self.pending = self.pending, None
        self.state = 'REACT'
        self.armed = False
        deadline = time.monotonic()+5.
        pose = self._robot_pose()
        while rclpy.ok() and pose is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
            pose = self._robot_pose()
        if pose is None:
            raise RuntimeError('REACT 时没有新鲜 map→robot TF，无法上报可靠坐标。')
        self.last_report = time.monotonic()
        self.report_count += 1
        payload = {
            'event_id': self.report_count,
            'stamp': self.get_clock().now().nanoseconds/1e9, 'wall_stamp': time.time(),
            'classes': [h[0] for h in detected['hits']], 'scores': [h[1] for h in detected['hits']],
            'robot_x': pose[0], 'robot_y': pose[1], 'robot_yaw': pose[2],
            'frame_id': self.config['global_frame'],
            'coordinate_role': 'robot_pose_at_response_not_object_position',
            'source_stamp': detected['source_stamp'], 'loop': self.lap,
            'waypoint_index': self.index,
        }
        report = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        self.report_pub.publish(String(data=report))
        self.get_logger().info(f'[REACT] 暂停 {self.config["react_seconds"]:.1f}s 并上报')
        self.get_logger().info('[REPORT] '+report)
        self._event('report', classes=payload['classes'])
        deadline = time.monotonic()+self.config['react_seconds']
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.05)
        self.state = 'PATROL'
        self._event('resume_same_waypoint')

    def _wait_active(self, name, deadline):
        client = self.create_client(GetState, f'/{name}/get_state')
        try:
            while rclpy.ok() and time.monotonic() < deadline:
                if not client.wait_for_service(timeout_sec=.2):
                    continue
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=.5)
                if future.done() and future.result() is not None and future.result().current_state.id == 3:
                    return
                rclpy.spin_once(self, timeout_sec=.1)
            if not rclpy.ok():
                raise ExternalShutdownException()
            raise RuntimeError(f'等待 {name} 激活超时，请检查 Nav2 日志。')
        finally:
            self.destroy_client(client)

    def run(self):
        self._event('waiting_for_navigation')
        self.get_logger().info('等待 Nav2 激活...')
        deadline = time.monotonic()+self.config['startup_timeout']
        self._wait_active('amcl', deadline)
        self.get_logger().info('按配置初始化仿真定位。' if self.config['initialize_pose']
                               else '请在 RViz 中用 2D Pose Estimate 设置初始位姿。')
        while rclpy.ok() and not self.initial_pose_received and time.monotonic() < deadline:
            if self.config['initialize_pose']:
                self.setInitialPose(self._make_goal(*self.config['initial_pose']))
            retry = time.monotonic()+1.
            while rclpy.ok() and not self.initial_pose_received and time.monotonic() < retry:
                rclpy.spin_once(self, timeout_sec=.1)
        if not rclpy.ok():
            raise ExternalShutdownException()
        if not self.initial_pose_received:
            raise RuntimeError('等待 AMCL 初始位姿超时。')
        self._wait_active('bt_navigator', deadline)
        self.pending = None
        self.get_logger().info('巡逻系统启动')
        while rclpy.ok() and (not self.config['loops'] or self.lap < self.config['loops']):
            self.state = 'PATROL'
            point = self.waypoints[self.index]
            self.get_logger().info(
                f'[PATROL] 第 {self.lap+1} 圈，前往航点 {self.index+1}/{len(self.waypoints)} {point}')
            self._event('patrol_goal', goal=list(point))
            accepted = self.goToPose(self._make_goal(*point))
            deadline = time.monotonic()+self.config['waypoint_timeout']
            outcome = 'rejected'
            if accepted:
                while rclpy.ok():
                    complete = self.isTaskComplete()
                    if self.pending is not None:
                        if not complete:
                            self._cancel_navigation()
                        self._react()
                        outcome = 'react'
                        break
                    if complete:
                        outcome = 'succeeded' if self.getResult() == TaskResult.SUCCEEDED else 'failed'
                        break
                    if time.monotonic() > deadline:
                        self._cancel_navigation()
                        outcome = 'timeout'
                        break
                    rclpy.spin_once(self, timeout_sec=.05)
            if outcome == 'react':
                continue  # Resume the interrupted waypoint instead of skipping it.
            if outcome == 'succeeded':
                self.completed_goals += 1
                self.get_logger().info(f'[PATROL] 航点 {self.index+1} 到达成功')
            else:
                self.failed_goals += 1
                self.get_logger().warning(f'[PATROL] 航点 {self.index+1} 结果={outcome}，记录后跳过')
            self._event('navigation_result', result=outcome)
            self.index += 1
            if self.index == len(self.waypoints):
                self.index = 0
                self.lap += 1
        self.state = 'DONE'
        self._event('done')
        self.get_logger().info(
            f'[DONE] 完成 {self.lap} 圈，到达 {self.completed_goals} 个航点，'
            f'失败 {self.failed_goals} 个，上报 {self.report_count} 次。')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PatrolFSM()
        node.run()
        if node.config['keep_alive']:
            node.get_logger().info('巡逻结束，保留上报供查看；按 Ctrl+C 退出。')
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            if rclpy.ok() and node.result_future is not None and not node.result_future.done():
                node.cancelTask()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
