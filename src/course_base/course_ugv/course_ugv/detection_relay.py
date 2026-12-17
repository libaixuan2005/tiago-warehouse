#!/usr/bin/env python3
"""Pass actual YOLO messages unchanged, optionally delaying delivery for Lab15."""
import heapq
import json
import time
import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64, String
from vision_msgs.msg import Detection2DArray


class DetectionRelay(Node):
    def __init__(self):
        super().__init__('detection_relay')
        self.declare_parameter('initial_delay_s', 0.)
        self.declare_parameter('max_delay_s', 3.)
        self.declare_parameter('queue_limit', 512)
        self.delay = float(self.get_parameter('initial_delay_s').value)
        self.maximum = float(self.get_parameter('max_delay_s').value)
        self.limit = int(self.get_parameter('queue_limit').value)
        if not 0 <= self.delay <= self.maximum or self.limit < 1:
            raise ValueError('Invalid delay/queue parameters')
        self.queue = []
        self.sequence = 0
        self.pub = self.create_publisher(Detection2DArray, '/detections', 10)
        self.events = self.create_publisher(String, '/relay_events', QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.sub = self.create_subscription(Detection2DArray, '/detections_raw', self.on_detection, 10)
        self.control = self.create_subscription(Float64, '/eval/detection_delay_s', self.on_control, 10)
        self.timer = self.create_timer(.01, self.flush)

    def on_control(self, message):
        if not math.isfinite(message.data) or not 0 <= message.data <= self.maximum:
            return
        self.delay = message.data
        self.events.publish(String(data=json.dumps(dict(event='delay_changed',delay_s=self.delay,
            stamp=self.get_clock().now().nanoseconds/1e9,wall_stamp=time.time()))))

    def on_detection(self, message):
        if self.delay == 0:
            self.pub.publish(message)
            return
        self.sequence += 1
        if len(self.queue) >= self.limit:
            heapq.heappop(self.queue)
        heapq.heappush(self.queue, (time.monotonic()+self.delay,self.sequence,message))

    def flush(self):
        now = time.monotonic()
        while self.queue and self.queue[0][0] <= now:
            self.pub.publish(heapq.heappop(self.queue)[2])


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DetectionRelay()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':main()
