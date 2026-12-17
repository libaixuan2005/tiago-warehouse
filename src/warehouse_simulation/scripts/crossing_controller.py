#!/usr/bin/env python3
"""两台 TIAGo 直行过路口。底盘按里程计行驶，Gazebo 状态仅用于确认灯色."""
import math
from functools import partial
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger


def stop_lines():
    """地图中的白线与控制器共用一组坐标."""
    package = Path(get_package_share_directory("warehouse_simulation"))
    world = ET.parse(package / "worlds/warehouse_signals.world")
    frame = world.find("./world/model[@name='stop_lines_and_red_lights']/link")
    return {
        side: tuple(map(
            float, frame.findtext(f"visual[@name='stop_{side}_visual']/pose").split()[:2]))
        for side in ("west", "east", "south", "north")
    }


class Car:
    def __init__(self, node, robot, axis, entry, exit_line):
        self.robot = robot
        x, y, yaw = node.declare_parameter(
            "start_" + axis, rclpy.Parameter.Type.DOUBLE_ARRAY).value

        # 两辆车的里程计都以出生时的车头为局部 +X。
        def forward(point):
            return (point[0] - x) * math.cos(yaw) + (point[1] - y) * math.sin(yaw)

        self.stop_at = forward(entry) - 0.55
        self.finish_at = forward(exit_line) + 1.25
        if not 0 < self.stop_at < self.finish_at:
            raise ValueError(f"{robot} 的出生位置与停车线不匹配")
        base = f"/{robot}/mobile_base_controller"
        self.velocity = node.create_publisher(Twist, base + "/cmd_vel_unstamped", 1)
        self.odom = None
        self.stamp = None
        node.create_subscription(Odometry, base + "/odom", self.update, qos_profile_sensor_data)

    def update(self, message):
        self.odom = message
        self.stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def drive_to(self, distance):
        """沿局部 X 轴直行，接近目标时减速，确认车轮停稳才返回 True."""
        pose = self.odom.pose.pose
        error = distance - pose.position.x
        command = Twist()
        if error > 0.025:
            q = pose.orientation
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            command.linear.x = min(0.32, 1.25 * error)
            command.angular.z = max(-0.25, min(0.25, -1.5 * yaw - pose.position.y))
        self.velocity.publish(command)
        return error <= 0.025 and abs(self.odom.twist.twist.linear.x) < 0.02


class Crossing(Node):
    def __init__(self):
        super().__init__("crossing_controller")
        lines = stop_lines()
        self.cars = {
            "ew": Car(self, "robot1", "ew", lines["west"], lines["east"]),
            "ns": Car(self, "robot2", "ns", lines["south"], lines["north"]),
        }
        self.lights = {}
        self.light_stamp = None
        self.pending = None
        self.queue = []
        self.switch = self.create_client(SetEntityState, "/warehouse_sim/set_entity_state")
        self.create_subscription(ModelStates, "/warehouse_sim/model_states",
                                 self.observe_lights, qos_profile_sensor_data)
        for axis in self.cars:
            self.create_service(Trigger, f"/crossing/{axis}_first", partial(self.choose, axis))
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, "/crossing/state", qos)
        self.transition("INITIALIZING")
        self.create_timer(0.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def transition(self, phase):
        self.phase = phase
        self.since = self.now()
        message = phase
        if phase == "CROSSING":
            message += " " + self.cars[self.queue[0]].robot
        self.status.publish(String(data=message))
        self.get_logger().info(message)

    def observe_lights(self, message):
        self.lights = {name: pose.position.z for name, pose in zip(message.name, message.pose)
                       if name in ("signal_ew", "signal_ns")}
        self.light_stamp = self.now()

    def confirmed(self, green=None):
        return all(abs(self.lights.get("signal_" + axis, math.inf)
                       - (0.0 if green == axis else -1.0)) < 0.01 for axis in self.cars)

    def set_light(self, axis, green):
        request = SetEntityState.Request()
        request.state.name = "signal_" + axis
        request.state.reference_frame = "world"
        request.state.pose.orientation.w = 1.0
        request.state.pose.position.z = 0.0 if green else -1.0
        return self.switch.call_async(request)

    def choose(self, first, request, response):
        if self.phase != "READY":
            response.message = f"当前阶段 {self.phase}，仅在 READY 时接受放行顺序。"
            return response
        self.queue = [first, "ns" if first == "ew" else "ew"]
        self.transition("ALL_RED")
        response.success = True
        response.message = " → ".join(self.cars[axis].robot for axis in self.queue)
        return response

    def stop(self):
        for car in self.cars.values():
            car.velocity.publish(Twist())

    def fail(self, reason):
        self.stop()
        self.get_logger().error(reason)
        self.transition("FAULT")
        if self.switch.service_is_ready():
            for axis in self.cars:
                self.set_light(axis, False)

    def tick(self):
        if self.phase in ("DONE", "FAULT"):
            return
        now = self.now()
        elapsed = now - self.since
        stamps = [self.light_stamp, *(car.stamp for car in self.cars.values())]
        fresh = all(stamp is not None and -0.2 <= now - stamp <= 0.6 for stamp in stamps)
        if self.phase == "INITIALIZING":
            if fresh and self.confirmed() and self.switch.service_is_ready():
                self.transition("APPROACH")
            elif elapsed > 45:
                self.fail("等待两台车的里程计和路口红灯超时")
            return
        if not fresh or elapsed < 0:
            self.fail("里程计、灯组状态或仿真时钟异常，两车停车")
            return
        if self.phase != "READY" and elapsed > 45:
            self.fail("当前阶段超时")
            return

        if self.phase in ("APPROACH", "READY", "ALL_RED") and not self.confirmed():
            self.fail("等待期间灯色异常")
            return
        if self.phase == "APPROACH":
            # 两个 drive_to 都需要在每一帧执行。
            parked = [car.drive_to(car.stop_at) for car in self.cars.values()]
            if all(parked):
                self.transition("READY")
                self.get_logger().info("两车已停车。请选择 /crossing/ew_first 或 /crossing/ns_first")
        elif self.phase == "READY":
            self.stop()
        elif self.phase == "ALL_RED":
            if elapsed >= 1.0:
                self.pending = self.set_light(self.queue[0], True)
                self.transition("SET_GREEN")
        elif self.phase in ("SET_GREEN", "SET_RED"):
            # 服务应答与实际灯组位姿都确认后，才改变通行权限。
            green = self.queue[0] if self.phase == "SET_GREEN" else None
            if elapsed > 3.0:
                self.fail("等待信号灯切换超时")
            elif self.pending.done():
                if self.pending.exception() or not self.pending.result().success:
                    self.fail("Gazebo 信号灯服务失败")
                elif self.confirmed(green):
                    if green:
                        self.transition("CROSSING")
                    else:
                        self.queue.pop(0)
                        self.transition("ALL_RED" if self.queue else "DONE")
        elif self.phase == "CROSSING":
            axis = self.queue[0]
            car = self.cars[axis]
            if not self.confirmed(axis):
                self.fail("通行期间灯色异常")
            elif car.drive_to(car.finish_at):
                self.pending = self.set_light(axis, False)
                self.transition("SET_RED")


def main():
    rclpy.init()
    node = Crossing()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
