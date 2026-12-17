#!/usr/bin/env python3
"""上报记录节点：订阅 /report，打印并追加写入 CSV（供评估脚本统计）。

输入的 /report 为 JSON 字符串（见 park_patrol.py 的 _publish_report）：
  {"stamp":..., "classes":[...], "scores":[...], "robot_x":..., "robot_y":...,
   "robot_yaw":..., "loop":..., "waypoint_index":...}

CSV 列：stamp, classes, scores, robot_x, robot_y, robot_yaw, loop, waypoint_index

用法：
  ros2 launch course_ugv park_patrol.launch.py        # 由 launch 自动拉起
  ros2 run course_ugv park_patrol_report              # 单独运行
"""

import csv
import json
import os
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String

CSV_HEADER = ['stamp', 'classes', 'scores', 'robot_x', 'robot_y',
              'robot_yaw', 'loop', 'waypoint_index']


class ReportLogger(Node):
    def __init__(self):
        super().__init__('park_patrol_report')
        self.declare_parameter('report_topic', '/report')
        self.declare_parameter('csv_path', '~/park_patrol_reports.csv')
        self.declare_parameter('verbose', True)

        topic = str(self.get_parameter('report_topic').value)
        raw_path = str(self.get_parameter('csv_path').value)
        self.csv_path = os.path.abspath(os.path.expanduser(raw_path))
        self.verbose = bool(self.get_parameter('verbose').value)

        os.makedirs(os.path.dirname(self.csv_path) or '.', exist_ok=True)
        self._lock = threading.Lock()
        self.count = 0
        self._write_header_if_needed()

        self.create_subscription(String, topic, self._on_report, 10)
        self.get_logger().info(f'上报记录已就绪：订阅 {topic}，写入 {self.csv_path}')

    def _write_header_if_needed(self):
        need_header = not os.path.exists(self.csv_path) or os.path.getsize(self.csv_path) == 0
        if need_header:
            with open(self.csv_path, 'w', newline='', encoding='utf-8') as f:
                csv.writer(f).writerow(CSV_HEADER)

    def _on_report(self, msg: String):
        self.count += 1
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            data = {'stamp': '', 'raw': msg.data}

        row = [
            data.get('stamp', ''),
            '/'.join(data.get('classes', [])) if isinstance(data.get('classes'), list) else data.get('classes', ''),
            '/'.join(str(s) for s in data.get('scores', [])) if isinstance(data.get('scores'), list) else data.get('scores', ''),
            data.get('robot_x', ''),
            data.get('robot_y', ''),
            data.get('robot_yaw', ''),
            data.get('loop', ''),
            data.get('waypoint_index', ''),
        ]
        with self._lock:
            with open(self.csv_path, 'a', newline='', encoding='utf-8') as f:
                csv.writer(f).writerow(row)

        if self.verbose:
            classes = data.get('classes', [])
            self.get_logger().info(
                f'#{self.count} 上报已记录：类别={classes} '
                f'位置=({data.get("robot_x", "?")}, {data.get("robot_y", "?")}) -> {self.csv_path}')


def main(args=None):
    rclpy.init(args=args)
    node = ReportLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
