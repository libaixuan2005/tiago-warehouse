"""轮式里程计连续预测位置，激光 ICP 校正累计漂移."""
from collections import deque

import numpy as np
from scipy.spatial import cKDTree

from course_tiago.localization import match_scan, rotation, wheel_pose
from course_tiago.navigation import wrap


def seconds(message):
    stamp = message.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def laser_points(scan):
    ranges = np.asarray(scan.ranges)
    angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
    valid = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)
    # base_laser_joint 位于底盘中心前方 20.2 cm。过滤充电座等自身反射。
    x = ranges[valid] * np.cos(angles[valid]) + 0.202
    y = ranges[valid] * np.sin(angles[valid])
    body = (x > -0.33) & (x < 0.38) & (np.abs(y) < 0.31)
    return np.column_stack((x[~body], y[~body]))


class LaserPose:
    def __init__(self, start, points):
        self.pose = np.array(start, dtype=float)
        self.points = points
        self.tree = cKDTree(points)
        self.wheels = deque(maxlen=60)
        self.odom_time = self.scan_time = self.match_time = -np.inf
        self.front = np.inf
        self.stopped = False

    def anchor(self, pose, wheel):
        # 计算 course_map <- odom 的二维刚体变换。
        self.yaw = wrap(pose[2] - wheel[2])
        self.offset = pose[:2] - rotation(self.yaw) @ wheel[:2]

    def predict(self, wheel):
        x, y = self.offset + rotation(self.yaw) @ wheel[:2]
        return np.array([x, y, wrap(self.yaw + wheel[2])])

    def odom(self, msg):
        wheel = wheel_pose(msg)
        if not self.wheels:
            self.anchor(self.pose, wheel)
        self.odom_time = seconds(msg)
        self.wheels.append((self.odom_time, wheel))
        self.pose = self.predict(wheel)
        twist = msg.twist.twist
        self.stopped = abs(twist.linear.x) < 0.015 and abs(twist.angular.z) < 0.035

    def scan(self, msg):
        if not self.wheels or seconds(msg) <= self.scan_time:
            return
        self.scan_time = seconds(msg)
        points = laser_points(msg)
        forward = points[(points[:, 0] > 0) & (np.abs(points[:, 1]) < 0.32)]
        self.front = float(forward[:, 0].min(initial=np.inf))

        # 使用扫描时刻的里程计匹配，再把校正应用到最新一帧，减少转弯延迟。
        t, wheel = min(self.wheels, key=lambda pair: abs(pair[0] - self.scan_time))
        if abs(t - self.scan_time) > 0.12 or len(points) < 8:
            return
        pose, good, _ = match_scan(points, self.predict(wheel), self.tree, self.points)
        if good:
            self.anchor(pose, wheel)
            self.pose = self.predict(self.wheels[-1][1])
            self.match_time = self.scan_time

    def ready(self, now):
        return (abs(now - self.odom_time) < 0.35 and abs(now - self.scan_time) < 0.35
                and abs(now - self.match_time) < 0.6)
