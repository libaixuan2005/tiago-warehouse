#!/usr/bin/env python3
"""单车自主导航。/warehouse/goal 接收站名或 stop，目标可在运行时更换."""
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from course_tiago.navigation import wrap
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from laser_pose import LaserPose
from local_control import ImitationController, rule_angular, rule_linear
from warehouse_map import WarehouseMap


def map_pose(stamp, xy, yaw):
    p = PoseStamped()
    p.header.frame_id = "course_map"
    p.header.stamp = stamp
    p.pose.position.x, p.pose.position.y = map(float, xy)
    p.pose.orientation.z = math.sin(yaw / 2)
    p.pose.orientation.w = math.cos(yaw / 2)
    return p


class Navigation(Node):
    def __init__(self):
        super().__init__("warehouse_navigation")
        start = list(self.declare_parameter("start", rclpy.Parameter.Type.DOUBLE_ARRAY).value)
        target = self.declare_parameter("target", "idle").value
        robot = self.declare_parameter("robot", "robot1").value
        self.fleet = self.declare_parameter("fleet", False).value
        self.permitted_until = float("-inf")
        if self.fleet:
            self.create_subscription(Bool, "/warehouse/fleet/permit", self.motion_permit, 1)
        topics = f"/warehouse/{robot}" if self.fleet else "/warehouse"
        share = Path(get_package_share_directory("warehouse_simulation"))
        self.world = WarehouseMap(share)
        controller = self.declare_parameter("controller", "rule").value
        if controller == "imitation":
            policy = ImitationController(share / "config/imitation.json")
            self.linear_speed, self.angular_speed = policy.linear, policy.angular
        elif controller == "rule":
            self.linear_speed, self.angular_speed = rule_linear, rule_angular
        else:
            raise ValueError(f"Unknown controller {controller}")
        self.goals = {**self.world.goals, "home": start}
        self.local = LaserPose(start, self.world.points)
        self.broadcaster = TransformBroadcaster(self)
        base = f"/{robot}/mobile_base_controller"
        self.velocity = self.create_publisher(Twist, base + "/cmd_vel_unstamped", 1)
        self.create_subscription(
            Odometry, base + "/odom", self.local.odom, qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, f"/{robot}/scan_raw", self.scan, qos_profile_sensor_data)
        self.create_subscription(String, topics + "/goal", self.command, 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, topics + "/navigation", qos)
        self.path_pub = self.create_publisher(NavPath, topics + "/path", qos)
        self.pose_pub = self.create_publisher(PoseStamped, topics + "/pose", 1)
        self.target = None
        self.phase = None
        self.command(String(data=target))
        self.create_timer(0.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def motion_permit(self, message):
        self.permitted_until = self.now() + 0.65 if message.data else float("-inf")

    def scan(self, msg):
        # 将激光定位的校正量接到机器人已有的 odom -> base_footprint 坐标链上。
        self.local.scan(msg)
        if not self.local.ready(self.now()):
            return
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = "course_map"
        tf.child_frame_id = "odom"
        tf.transform.translation.x, tf.transform.translation.y = map(float, self.local.offset)
        tf.transform.rotation.z = math.sin(self.local.yaw / 2)
        tf.transform.rotation.w = math.cos(self.local.yaw / 2)
        self.broadcaster.sendTransform(tf)

    def report(self, phase, detail=""):
        if self.phase == phase:
            return
        self.phase = phase
        text = f"{phase} {self.target or ''} {detail}".strip()
        self.status.publish(String(data=text))
        self.get_logger().info(text)

    def finish(self, phase, detail):
        self.velocity.publish(Twist())
        self.report(phase, detail)
        self.target = None

    def command(self, msg):
        name = msg.data.strip().lower()
        reserved = None
        if self.fleet and name not in ("stop", "idle"):
            # 车队模式必须沿调度器已检查的同一条轨迹行驶。
            try:
                task = json.loads(msg.data)
                name = task["station"]
                reserved = task["path"]
                self.validate_route(name, reserved)
            except (KeyError, TypeError, ValueError, IndexError) as exc:
                self.finish("FAILED", f"拒绝无效预约 {exc}")
                return
        if name.upper() in self.goals:
            name = name.upper()
        if name not in self.goals and name not in ("stop", "idle"):
            self.get_logger().warning(f"忽略未知目标 {name}，可选 {', '.join(self.goals)}, stop")
            return
        self.velocity.publish(Twist())
        self.phase = None
        self.reserved = reserved
        self.path = []
        self.publish_path()
        self.blocked_since = None
        if name in ("stop", "idle"):
            self.finish("IDLE", "等待 /warehouse/goal")
            return
        self.target = name
        self.goal = self.goals[name]
        self.started = self.now()
        self.report("WAITING", "等待里程计、激光匹配和底盘停稳")

    def validate_route(self, station, path):
        if station not in self.goals or not 2 <= len(path) <= 500:
            raise ValueError("目标或路径长度错误")
        for point in path:
            if len(point) != 2 or not all(math.isfinite(v) for v in point):
                raise ValueError("路径点无效")
            if not self.world.planner.free(*point):
                raise ValueError("路径点被占用")
        if math.dist(path[-1], self.goals[station][:2]) > 0.001:
            raise ValueError("预约终点与站点不符")
        if not all(self.world.planner.line_free(a, b) for a, b in zip(path, path[1:])):
            raise ValueError("预约路线穿过障碍")

    def publish_path(self):
        msg = NavPath()
        msg.header.frame_id = "course_map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for point in self.path:
            msg.poses.append(map_pose(msg.header.stamp, point, 0.0))
        self.path_pub.publish(msg)

    def plan(self):
        try:
            start = self.local.pose[:2].tolist()
            if self.reserved and math.dist(start, self.reserved[0]) > 0.07:
                raise RuntimeError("当前位置与预约起点不符")
            self.path = self.reserved or self.world.route(start, self.goal)
        except RuntimeError as error:
            self.finish("FAILED", str(error))
            return
        self.index = 1
        self.aligning = False
        self.publish_path()
        route = " -> ".join(f"({x:.2f},{y:.2f})" for x, y in self.path)
        self.report("PLANNED", route)

    def tick(self):
        now = self.now()
        if not self.local.ready(now):
            self.velocity.publish(Twist())
            if self.target:
                self.report("WAITING", "定位数据不足，已停车")
                if now - self.started > 180:
                    self.finish("FAILED", "定位超时，请检查 /robot1/scan_raw 和里程计")
            return

        x, y, yaw = self.local.pose
        self.pose_pub.publish(map_pose(self.get_clock().now().to_msg(), (x, y), yaw))
        if not self.target:
            return
        if now - self.started > 180:
            self.finish("FAILED", "导航超时")
            return
        if self.fleet and now >= self.permitted_until:
            self.velocity.publish(Twist())
            self.report("LINK_STOPPED" if self.local.stopped else "LINK_WAIT",
                        "等待调度器恢复运动许可，保留当前路线")
            return
        if self.phase in ("LINK_WAIT", "LINK_STOPPED"):
            self.report("LINK_RESUMED", "恢复运动许可")
        if not self.path:
            # 换目标时先刹停，再按新位置规划，避免使用上一条路线的起点。
            self.velocity.publish(Twist())
            if self.local.stopped:
                self.plan()
            return

        tx, ty = self.path[self.index]
        distance = math.hypot(tx - x, ty - y)
        cmd = Twist()
        final = self.index == len(self.path) - 1
        if not final and distance < 0.035:
            self.index += 1
            self.velocity.publish(cmd)
            return

        # 进入最后的对正阶段后允许少量轮胎侧滑和测距噪声，避免反复切换
        # “追最后几厘米”和“原地调整朝向”。偏离超过 4.5 cm 才重新接近。
        self.aligning = final and distance < (0.045 if self.aligning else 0.023)
        if self.aligning:
            angle = wrap(self.goal[2] - yaw)
            if abs(angle) < 0.055:
                self.velocity.publish(cmd)
                if self.local.stopped:
                    self.finish("ARRIVED", f"已停稳，定位 ({x:.3f}, {y:.3f})，误差 {distance:.3f} m")
                return
        else:
            angle = wrap(math.atan2(ty - y, tx - x) - yaw)
            if abs(angle) < 0.14:
                cmd.linear.x = self.linear_speed(distance)

        cmd.angular.z = self.angular_speed(angle)
        # TIAGo 在 Gazebo 中原地转向时低速会卡在静摩擦区。
        # 只在纯旋转时补偿，沿直线行驶时仍可微调方向。
        if cmd.linear.x == 0.0 and abs(cmd.angular.z) < 0.32:
            cmd.angular.z = math.copysign(0.32, angle)
        # 激光只检查将要驶入的走廊。临近终点时缩短检测距离，允许贴近停靠位。
        if cmd.linear.x > 0 and self.local.front < min(0.62, distance + 0.41):
            self.velocity.publish(Twist())
            if self.blocked_since is None:
                self.blocked_since = now
            self.report("BLOCKED", "前方有障碍，等待通道恢复")
            if now - self.blocked_since > 12:
                self.finish("FAILED", "通道持续被挡，已停车")
            return
        self.blocked_since = None
        self.report("MOVING", "沿规划路径行驶")
        self.velocity.publish(cmd)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = Navigation()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.velocity.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
