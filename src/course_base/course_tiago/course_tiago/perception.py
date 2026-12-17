"""Color instance segmentation + calibrated RGB-D back-projection (no simulator poses)."""
import json
import time

import cv2
import numpy as np
import rclpy
from std_msgs.msg import String

from .ros_io import RobotIO


RANGES = {
    'red': [((0, 80, 55), (12, 255, 255)), ((168, 80, 55), (180, 255, 255))],
    'green': [((35, 65, 45), (88, 255, 255))],
    'blue': [((94, 80, 50), (137, 255, 255))],
}


def masks(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    result = {}
    for color, ranges in RANGES.items():
        mask = np.zeros(image.shape[:2], dtype=np.uint8)
        for low, high in ranges:
            mask |= cv2.inRange(hsv, np.array(low), np.array(high))
        result[color] = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return result


def reconstruct(mask, depth, intrinsics, rotation, translation, size=(.06, .06, .08)):
    """Fit the center of a known-size, approximately axis-aligned colored block.

    Visible surfaces are not the object center. Their 3-D extents and viewing
    direction determine the half-size correction; Z uses the visible top face.
    """
    inside = cv2.erode(mask, np.ones((3, 3), np.uint8)) > 0
    rows, cols = np.nonzero(inside & np.isfinite(depth) & (depth > .15) & (depth < 3.5))
    if len(rows) < 30:
        raise ValueError('Insufficient valid depth inside the object mask')
    stride = max(1, len(rows) // 2000)
    rows, cols = rows[::stride], cols[::stride]
    z = depth[rows, cols]
    fx, fy, cx, cy = intrinsics
    optical = np.stack(((cols-cx)*z/fx, (rows-cy)*z/fy, z), axis=1)
    points = optical @ rotation.T + translation
    # Reject depth discontinuities/background leakage before estimating extents.
    median = np.median(points, axis=0)
    points = points[np.linalg.norm(points-median, axis=1) < .16]
    if len(points) < 30:
        raise ValueError('Depth cluster rejected')
    low, high = np.percentile(points, [2, 98], axis=0)
    if np.any(high-low > np.array(size)*2.5):
        raise ValueError('Colored region is too large to be a task block')
    center = (low+high)/2
    for axis in (0, 1):
        if high[axis]-low[axis] < size[axis]*.70:
            center[axis] = (low[axis]+size[axis]/2 if translation[axis] < median[axis]
                            else high[axis]-size[axis]/2)
    center[2] = high[2]-size[2]/2
    if not .35 < center[2] < 1.1:
        raise ValueError('Not a tabletop block')
    return center.tolist(), len(points)


def detect(io):
    if io.rgb is None or io.depth is None or io.camera is None:
        return []
    if time.monotonic()-min(io.rgb_received, io.depth_received) > 1.0:
        return []
    rgb_header, depth_header = io.rgb_stamp, io.depth_stamp
    rgb_t = rgb_header.stamp.sec + rgb_header.stamp.nanosec/1e9
    depth_t = depth_header.stamp.sec + depth_header.stamp.nanosec/1e9
    if abs(rgb_t-depth_t) > .08:
        return []
    image, depth = io.rgb.copy(), io.depth.copy()
    if image.shape[:2] != depth.shape:
        raise RuntimeError('RGB/depth are not aligned')
    # Query the transform at image time, after synchronization checks.
    tf = io.buffer.lookup_transform('course_map', depth_header.frame_id,
                                    rclpy.time.Time.from_msg(depth_header.stamp),
                                    timeout=rclpy.duration.Duration(seconds=.2)).transform
    from .ros_io import frame
    transform = frame(tf.translation, tf.rotation)
    rotation = np.array([[transform.M[i, j] for j in range(3)] for i in range(3)])
    translation = np.array(list(transform.p))
    k = io.camera.k
    intrinsics = (k[0], k[4], k[2], k[5])
    detections = []
    for color, mask in masks(image).items():
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < 70:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            if not .25 < w/max(h, 1) < 3.5:
                continue
            instance = np.zeros_like(mask)
            cv2.drawContours(instance, [contour], -1, 255, -1)
            try:
                xyz, count = reconstruct(instance, depth, intrinsics, rotation, translation)
            except ValueError:
                continue
            detections.append({'color': color, 'position': xyz, 'bbox': [x, y, w, h],
                               'depth_points': count, 'image_stamp': depth_t,
                               'frame_id': 'course_map', 'method': 'hsv_rgbd'})
    return detections


def main():
    rclpy.init()
    io = RobotIO('course_tiago_perception')
    publisher = io.create_publisher(String, '/course/detections', 10)
    try:
        while rclpy.ok():
            start = time.monotonic()
            try:
                items = detect(io)
                publisher.publish(String(data=json.dumps({'detections': items,
                    'stamp': io.get_clock().now().nanoseconds/1e9,
                    'latency_ms': (time.monotonic()-start)*1000})))
            except Exception as exc:
                io.get_logger().warning(str(exc), throttle_duration_sec=5)
            time.sleep(.15)
    except KeyboardInterrupt:
        pass
    finally:
        io.close()
        rclpy.shutdown()
