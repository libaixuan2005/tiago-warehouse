"""Fleet-only setup for V1's feedback loop on an inventory-free V2 map."""
import json
from pathlib import Path

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from . import legacy  # noqa: F401
from .scene import ZONES
from warehouse_perception.blockage import Confirmation, detect_block
from warehouse_planning.windows import route_key
from navigate import Navigation, map_pose
from laser_pose import LaserPose, laser_points, seconds
from local_control import rule_angular, rule_linear
from warehouse_map import WarehouseMap


class FleetNavigation(Navigation):
    def __init__(self):
        Node.__init__(self, 'v2_navigation')
        start = list(self.declare_parameter('start', rclpy.Parameter.Type.DOUBLE_ARRAY).value)
        robot = self.declare_parameter('robot', '').value
        self.robot = robot
        self.timed = self.declare_parameter('traffic', 'geometric').value == 'timed'
        self.lease_stamp, self.lease = -float('inf'), None
        if self.timed:
            self.create_subscription(String, '/warehouse/v2/leases', self.renew, 1)
        self.world = WarehouseMap(Path(self.declare_parameter('layout', '').value))
        self.fleet = True
        self.permitted_until = float('-inf')
        self.create_subscription(Bool, '/warehouse/fleet/permit', self.motion_permit, 1)
        self.linear_speed, self.angular_speed = rule_linear, rule_angular
        tracking = self.declare_parameter('tracking', 'rule').value
        self.ppo = tracking == 'ppo'
        if tracking == 'mpc':
            from warehouse_planning.mpc import SegmentMPC
            self.tracker = SegmentMPC()
            self.get_logger().info('SegmentMPC enabled')
        elif tracking == 'ppo':
            from warehouse_planning.ppo import SegmentPPO
            self.tracker = SegmentPPO()
            self.get_logger().info('SegmentPPO enabled sha256='+self.tracker.sha256)
        elif tracking != 'rule':
            raise ValueError('Unknown tracking controller '+tracking)
        if tracking != 'rule':
            self.linear_speed, self.angular_speed = self.predict_speed, self.predict_turn
        self.goals = {**self.world.goals, 'home': start}
        self.local = LaserPose(start, self.world.points)
        self.broadcaster = TransformBroadcaster(self)
        base = f'/{robot}/mobile_base_controller'
        topics = f'/warehouse/{robot}'
        self.velocity = self.create_publisher(Twist, base + '/cmd_vel_unstamped', 1)
        self.create_subscription(Odometry, base+'/odom', self.local.odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, f'/{robot}/scan_raw', self.scan, qos_profile_sensor_data)
        self.create_subscription(String, topics+'/goal', self.command, 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, topics+'/navigation', qos)
        self.path_pub = self.create_publisher(NavPath, topics+'/path', qos)
        self.pose_pub = self.create_publisher(PoseStamped, topics+'/pose', 1)
        self.alert = self.create_publisher(String, topics+'/obstruction', 5)
        self.create_subscription(String, topics+'/detour', self.detour, 5)
        self.peers = {}
        for other in ('robot1', 'robot2', 'robot3'):
            if other != robot:
                self.create_subscription(PoseStamped, '/warehouse/'+other+'/pose',
                                         lambda msg, r=other: self.peer_position(r, msg), 1)
        self.next_ticket = 0
        self.target = self.phase = None
        self.command(String(data='idle'))
        self.create_timer(.05, self.tick)

    def peer_position(self, robot, msg):
        if msg.header.frame_id == 'course_map':
            p = msg.pose.position
            self.peers[robot] = (p.x, p.y)

    def command(self, msg):
        self.ticket = None
        self.docking_logged = False
        self.confirmation = Confirmation()
        super().command(msg)
        self.key = route_key(self.reserved) if self.target and self.reserved else None

    def renew(self, msg):
        stamp, passes = json.loads(msg.data)
        if stamp >= self.lease_stamp:
            self.lease_stamp = stamp
            self.lease = passes.get(self.robot)

    def scan(self, msg):
        super().scan(msg)
        if (not self.target or not self.path or self.ticket is not None
                or not self.local.ready(self.now())):
            return
        face = detect_block(laser_points(msg), self.local.pose, self.path[self.index],
                            self.world.planner.rectangles, self.peers.values())
        self.confirmation.add(seconds(msg), face)

    def detour(self, msg):
        data = json.loads(msg.data)
        if (self.ticket is None or data.get('ticket') != self.ticket
                or self.target != data.get('station')):
            return
        self.command(msg)  # Includes the usual route validation and stop-before-start checks.

    def predict_speed(self, distance):
        # V1 asks for forward speed only when aligned with the next waypoint.
        speed, self.predicted_turn = self.tracker.control(
            self.local.pose, self.path[self.index-1], self.path[self.index])
        # Leave room for the loaded base to brake before the final yaw correction.
        # Limit only rolling commands on the last approach, never in-place turns.
        if self.ppo and self.target in ZONES and self.index == len(self.path)-1:
            speed = min(speed, .14, rule_linear(distance))
            self.predicted_turn = max(-.15, min(.15, self.predicted_turn))
            if not self.docking_logged:
                self.get_logger().info(f'PPO docking limits active at {self.target}')
                self.docking_logged = True
        return speed

    def predict_turn(self, angle):
        return rule_angular(angle) if self.predicted_turn is None else self.predicted_turn

    def tick(self):
        self.predicted_turn = None
        now = self.now()
        if not self.target or not self.local.ready(now) or now >= self.permitted_until:
            return super().tick()
        if (self.timed and self.ticket is None and
                (not -.1 <= now-self.lease_stamp <= .40 or self.lease != [self.key, ''])):
            self.velocity.publish(Twist())
            x, y, yaw = self.local.pose
            self.pose_pub.publish(map_pose(self.get_clock().now().to_msg(), (x, y), yaw))
            self.report('SLOT_WAIT', '等待通行时间窗或路口清空')
            if now-self.started > 180:
                self.finish('FAILED', '通行时间窗超时')
            return
        if self.ticket is None and not self.confirmation.samples:
            return super().tick()
        self.velocity.publish(Twist())
        x, y, yaw = self.local.pose
        self.pose_pub.publish(map_pose(self.get_clock().now().to_msg(), (x, y), yaw))
        if self.ticket is not None:
            if now-self.requested_at > 35:
                self.finish('FAILED', '无法在规定时间内安全绕行')
            return
        self.report('SCANNING', '检测到未知障碍，停车复核')
        face = self.confirmation.confirmed()
        if face is not None and self.local.stopped:
            self.next_ticket += 1
            self.ticket = self.next_ticket
            self.requested_at = now
            self.alert.publish(String(data=json.dumps(dict(
                station=self.target, ticket=self.ticket, face=face,
                scans=len(self.confirmation.samples)))))
            self.report('DETOUR', '保持停车，等待调度器重新预约')
        elif now-self.started > 180:
            self.finish('FAILED', '障碍物持续遮挡')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = FleetNavigation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.velocity.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
