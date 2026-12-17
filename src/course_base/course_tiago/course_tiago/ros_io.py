"""ROS communications with a background executor and bounded synchronous calls."""
import threading
import time

import PyKDL as kdl
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor,ExternalShutdownException,ShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan
from tf2_ros import Buffer, TransformListener


def frame(position, quaternion):
    return kdl.Frame(kdl.Rotation.Quaternion(quaternion.x, quaternion.y, quaternion.z, quaternion.w),
                     kdl.Vector(position.x, position.y, position.z))


class RobotIO(Node):
    def __init__(self, name='course_tiago_mission'):
        super().__init__(name, parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.bridge = CvBridge()
        self.rgb = self.depth = self.camera = self.joints = self.odom = self.scan = None
        self.map_pose=None;self.map_received=0.
        self.rgb_stamp = self.depth_stamp = None
        self.rgb_received = self.depth_received = self.odom_received = self.scan_received = 0.0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        # Reliable delivery is necessary for large images on this Cyclone DDS setup.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, '/head_front_camera/rgb/image_raw', self.on_rgb, qos)
        self.create_subscription(Image, '/head_front_camera/depth/image_raw', self.on_depth, qos)
        self.create_subscription(CameraInfo, '/head_front_camera/rgb/camera_info', lambda m: setattr(self, 'camera', m), qos)
        self.create_subscription(JointState, '/joint_states', lambda m: setattr(self, 'joints', m), 10)
        self.create_subscription(Odometry, '/mobile_base_controller/odom', self.on_odom, 10)
        self.create_subscription(Odometry, '/course/localization', self.on_map, 10)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos)
        self.velocity = self.create_publisher(Twist, '/cmd_vel', 10)
        # Each robot already has its own ROS thread. A single-threaded executor
        # avoids Humble's queued worker callbacks surviving Executor.shutdown().
        self._closing = threading.Event()
        self._closed = False
        self._runner = SingleThreadedExecutor()
        self._runner.add_node(self)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()
        self._course_services = {}
        self._course_actions = {}

    def _spin(self):
        try:
            while not self._closing.is_set() and self.context.ok():
                self._runner.spin_once(timeout_sec=.1)
        except (ExternalShutdownException,ShutdownException):
            pass

    def on_rgb(self, message):
        self.rgb = self.bridge.imgmsg_to_cv2(message, 'bgr8').copy()
        self.rgb_stamp = message.header
        self.rgb_received = time.monotonic()

    def on_depth(self, message):
        self.depth = self.bridge.imgmsg_to_cv2(message, 'passthrough').copy()
        if message.encoding == '16UC1':
            self.depth = self.depth.astype('float32') * .001
        self.depth_stamp = message.header
        self.depth_received = time.monotonic()

    def on_odom(self, message):
        self.odom = message
        self.odom_received = time.monotonic()

    def on_scan(self, message):
        self.scan = message
        self.scan_received = time.monotonic()

    def on_map(self,message):
        self.map_pose=message
        self.map_received=time.monotonic()

    def wait(self, predicate, timeout=20, description='robot data'):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            if predicate():
                return
            time.sleep(.02)
        raise RuntimeError(f'Timeout waiting for {description}')

    def future(self, future, timeout=30):
        self.wait(future.done, timeout, 'ROS response')
        return future.result()

    def call(self, service_type, name, request, timeout=30):
        if name not in self._course_services:
            self._course_services[name] = self.create_client(service_type, name)
        client = self._course_services[name]
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError(f'Service unavailable: {name}')
        return self.future(client.call_async(request), timeout)

    def action(self, action_type, name, goal, timeout=150):
        if name not in self._course_actions:
            self._course_actions[name] = ActionClient(self, action_type, name)
        client = self._course_actions[name]
        if not client.wait_for_server(timeout_sec=15):
            raise RuntimeError(f'Action unavailable: {name}')
        handle = self.future(client.send_goal_async(goal), 20)
        if not handle.accepted:
            raise RuntimeError(f'Action rejected: {name}')
        future = handle.get_result_async()
        try:
            return self.future(future, timeout).result
        except Exception:
            self.future(handle.cancel_goal_async(), 5)
            raise

    def transform(self, target, source):
        value = self.buffer.lookup_transform(target, source, rclpy.time.Time()).transform
        return frame(value.translation, value.rotation)

    def stop(self):
        self.velocity.publish(Twist())

    def close(self):
        if self._closed:return
        if self.context.ok():self.stop()
        self._closing.set();self._runner.wake()
        self.thread.join(timeout=10)
        if self.thread.is_alive():
            raise RuntimeError('ROS callback thread did not stop; node destruction deferred')
        self._runner.remove_node(self)
        self._runner.shutdown(timeout_sec=3)
        for client in self._course_actions.values():client.destroy()
        self._course_actions.clear()
        self.listener.unregister()
        self.destroy_node()
        self._closed=True
