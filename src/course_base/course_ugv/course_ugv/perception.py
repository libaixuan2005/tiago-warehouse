#!/usr/bin/env python3
"""感知节点：订阅相机图像，使用 YOLOv8 检测目标，发布检测框与标注图。

话题：
  sub : <image_topic> (sensor_msgs/Image)            默认 /camera/image_raw
  pub : /detections      (vision_msgs/Detection2DArray)
  pub : /detections_image (sensor_msgs/Image)         画了框的图，可用 rqt_image_view 看

依赖：ultralytics, opencv-python, cv_bridge, vision_msgs
（ultralytics 未安装时自动降级为"空检测"，节点仍可运行，便于先跑通管线。）
"""
import json
import math
import time

import cv2
import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import (
    Detection2DArray, Detection2D, ObjectHypothesisWithPose, BoundingBox2D)
from cv_bridge import CvBridge

try:
    from ultralytics import YOLO
    HAVE_YOLO = True
except Exception:
    HAVE_YOLO = False


class Perception(Node):
    def __init__(self):
        super().__init__('perception')
        self.bridge = CvBridge()
        self.declare_parameter('model', 'yolov8n.pt')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('conf', 0.5)
        self.declare_parameter('publish_image', True)
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('threads', 4)
        self.declare_parameter('frame_stride', 1, ParameterDescriptor(read_only=True))
        self.declare_parameter('publish_metrics', False, ParameterDescriptor(read_only=True))
        self.frame_stride = self.get_parameter('frame_stride').value
        if not isinstance(self.frame_stride, int) or self.frame_stride < 1:
            raise ValueError('frame_stride must be a positive integer')
        self.received_frames = self.processed_frames = 0
        self.metrics_pub = self.create_publisher(String, '/perception_metrics', 10)
        conf = float(self.get_parameter('conf').value)
        threads = self.get_parameter('threads').value
        if not math.isfinite(conf) or not 0.0 <= conf <= 1.0:
            raise ValueError('conf 必须在 0 到 1 之间')
        if threads < 1:
            raise ValueError('threads 必须至少为 1')
        self.add_on_set_parameters_callback(self.validate_parameters)

        img_topic = self.get_parameter('image_topic').value
        self.pub_dets = self.create_publisher(Detection2DArray, '/detections', 10)
        self.pub_img = self.create_publisher(Image, '/detections_image', 10)
        self.model = None
        if HAVE_YOLO:
            import torch
            torch.set_num_threads(threads)
            self.model = YOLO(self.get_parameter('model').value)
            self.get_logger().info(f'YOLOv8 loaded: {self.get_parameter("model").value}')
        else:
            self.get_logger().warn('ultralytics 未安装，降级为无检测模式（仅转发图像）。')

        # 与 Best Effort 相机兼容；推理忙时只保留最新的一帧。
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(Image, img_topic, self.cb, qos)
        self.get_logger().info(f'订阅图像话题: {img_topic}')

    def validate_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'conf':
                value = float(parameter.value)
                if not math.isfinite(value) or not 0.0 <= value <= 1.0:
                    return SetParametersResult(successful=False, reason='conf 必须在 0 到 1 之间')
            if parameter.name in ('model', 'image_topic', 'device', 'threads'):
                return SetParametersResult(successful=False, reason=f'{parameter.name} 修改后需重启节点')
        return SetParametersResult(successful=True)

    def cb(self, msg: Image):
        self.received_frames += 1
        if (self.received_frames-1) % self.frame_stride:
            return
        started = time.perf_counter()
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'图像转换失败: {e}', throttle_duration_sec=2.0)
            return

        dets = Detection2DArray()
        dets.header = msg.header
        annotated = frame.copy() if self.get_parameter('publish_image').value else None

        if self.model is not None:
            conf = float(self.get_parameter('conf').value)
            results = self.model.predict(frame, conf=conf, verbose=False,
                                         device=self.get_parameter('device').value)
            for r in results:
                for b in r.boxes:
                    x1, y1, x2, y2 = [float(v) for v in b.xyxy[0].tolist()]
                    cls = int(b.cls[0])
                    name = self.model.names[cls]
                    score = float(b.conf[0])
                    d = Detection2D()
                    d.header = msg.header
                    bb = BoundingBox2D()
                    # Humble 的 center 是 Pose2D，像素坐标位于其 position 字段。
                    bb.center.position.x = (x1 + x2) / 2.0
                    bb.center.position.y = (y1 + y2) / 2.0
                    bb.size_x = x2 - x1
                    bb.size_y = y2 - y1
                    d.bbox = bb
                    hyp = ObjectHypothesisWithPose()
                    hyp.hypothesis.class_id = str(name)
                    hyp.hypothesis.score = score
                    d.results.append(hyp)
                    dets.detections.append(d)
                    # 画框 + 标签
                    if annotated is not None:
                        cv2.rectangle(annotated, (int(x1), int(y1)), (int(x2), int(y2)),
                                      (0, 255, 0), 2)
                        cv2.putText(annotated, f'{name} {score:.2f}',
                                    (int(x1), max(16, int(y1) - 5)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        self.pub_dets.publish(dets)
        if annotated is not None:
            try:
                output = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
                output.header = msg.header
                self.pub_img.publish(output)
            except Exception as exc:
                self.get_logger().error(f'标注图发布失败: {exc}', throttle_duration_sec=2.0)
        self.processed_frames += 1
        if self.get_parameter('publish_metrics').value:
            payload = dict(source_stamp=[msg.header.stamp.sec, msg.header.stamp.nanosec],
                           callback_wall_s=time.perf_counter()-started,
                           received_frames=self.received_frames, processed_frames=self.processed_frames,
                           frame_stride=self.frame_stride, wall_stamp=time.time())
            self.metrics_pub.publish(String(data=json.dumps(payload)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Perception()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # A signal can invalidate the context while an inference callback publishes.
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
