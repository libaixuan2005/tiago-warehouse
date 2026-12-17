"""用多帧 YOLO 检测框、对齐深度图及带时间戳的 TF 估计纸箱中心."""
import io
import json
from pathlib import Path
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
from course_tiago.ros_io import frame
import cv2
import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import TransformException

from delivery_scene import HEIGHT, SIZE


class NoTarget(RuntimeError):
    """缺少可靠目标，底盘留在取货位置."""


def estimate_center(depth, k, rotation, translation, bbox, shelf_xy):
    """将检测框中的深度点反投影到地图，利用箱体顶面估计中心."""
    x1, y1, x2, y2 = map(round, bbox)
    h, w = depth.shape
    x1, y1 = max(x1, 0), max(y1, 0)
    x2, y2 = min(x2, w), min(y2, h)
    if x2 - x1 < 6 or y2 - y1 < 6 or k[0] <= 0 or k[4] <= 0:
        raise ValueError("无效的检测框或相机内参")
    v, u = np.mgrid[y1:y2, x1:x2]
    z = depth[v, u]
    ok = np.isfinite(z) & (z > 0.15) & (z < 3.0)
    z, u, v = z[ok], u[ok], v[ok]
    optical = np.column_stack(((u - k[2]) * z / k[0], (v - k[5]) * z / k[4], z))
    points = optical @ rotation.T + translation
    # 以可见顶面为准。只取前侧面会让抓取点偏向相机。
    top = points[np.abs(points[:, 2] - (HEIGHT + SIZE[2])) < 0.012]
    if len(top) < 30:
        raise ValueError("没有足够的箱顶深度点")
    lo, hi = np.percentile(top[:, :2], [2, 98], axis=0)
    if np.any(hi - lo < 0.034) or np.any(hi - lo > 0.09):
        raise ValueError("点云尺寸与纸箱不符")
    x, y = (lo + hi) / 2
    if not (-0.39 < x - shelf_xy[0] < -0.20 and abs(y - shelf_xy[1]) < 0.24):
        raise ValueError("纸箱不在目标货架的可抓取区域")
    # 纸箱静止在已知高度的层板上，使用支撑面约束消除深度噪声。
    return [float(x), float(y), HEIGHT + SIZE[2] / 2]


def capture(robot, count=4):
    """等待停车后的新图像。每个时间戳最多使用一次."""
    samples = []
    deadline = time.monotonic() + 10
    after = robot.get_clock().now().nanoseconds + 250_000_000
    while time.monotonic() < deadline and robot.context.ok():
        time.sleep(0.025)
        rgb, depth = robot.rgb_stamp, robot.depth_stamp
        if not (rgb and depth and robot.camera):
            continue
        stamp = Time.from_msg(depth.stamp)
        rgb_ns = Time.from_msg(rgb.stamp).nanoseconds
        if min(stamp.nanoseconds, rgb_ns) <= after or abs(stamp.nanoseconds - rgb_ns) > 40_000_000:
            continue
        color, distances = robot.rgb.copy(), robot.depth.copy()
        if rgb is not robot.rgb_stamp or depth is not robot.depth_stamp:
            continue
        if color.shape[:2] != distances.shape:
            raise RuntimeError("彩色图和深度图未对齐")
        try:
            tf = robot.buffer.lookup_transform("course_map", depth.frame_id, stamp,
                                               timeout=Duration(seconds=0.4)).transform
        except TransformException:
            continue
        pose = frame(tf.translation, tf.rotation)
        rotation = np.array([[pose.M[i, j] for j in range(3)] for i in range(3)])
        translation = np.array(list(pose.p))
        samples.append((color, distances, robot.camera.k, rotation, translation))
        after = max(stamp.nanoseconds, rgb_ns)
        if len(samples) == count:
            return samples
    raise RuntimeError("未收到足够的同步 RGB-D 图像和相机坐标变换")


def detect(images):
    workspace = Path(get_package_prefix("course_warehouse")).parents[1]
    weights = workspace / "warehouse/training/warehouse_v1/weights/best.pt"
    if not weights.is_file():
        raise RuntimeError(f"找不到仓库 YOLO 权重 {weights}")
    data = io.BytesIO()
    np.save(data, np.stack(images), allow_pickle=False)
    # -E 让独立进程使用已安装的用户版 torch。只传相机图像，不传场景文件。
    result = subprocess.run(
        [sys.executable, "-E", str(Path(__file__).with_name("box_yolo.py")), str(weights)],
        input=data.getvalue(), capture_output=True, timeout=50)
    if result.returncode:
        raise RuntimeError("YOLO 推理失败 " + result.stderr.decode(errors="replace")[-500:])
    return json.loads(result.stdout.splitlines()[-1])


def locate(robot, shelf_xy, output):
    samples = capture(robot)
    cv2.imwrite(str(output / "camera.png"), samples[-1][0])
    result = detect([sample[0] for sample in samples])
    valid = []
    for sample, boxes in zip(samples, result["boxes"]):
        if len(boxes) != 1:
            continue
        try:
            center = estimate_center(*sample[1:], boxes[0]["bbox"], shelf_xy)
        except ValueError as exc:
            robot.get_logger().warning(str(exc))
            continue
        valid.append((center, boxes[0], sample[0]))
    if len(valid) < 3:
        raise NoTarget("没有稳定识别到唯一纸箱，取消抓取")
    points = np.array([item[0] for item in valid])
    center = np.median(points, axis=0)
    if np.max(np.linalg.norm(points - center, axis=1)) > 0.01:
        raise NoTarget("多帧定位偏差超过 1 cm，取消抓取")
    _, best, image = max(valid, key=lambda item: item[1]["confidence"])
    info = dict(best, device=result["device"], frames=len(valid), frame="course_map",
                position=center.tolist())
    (output / "vision.json").write_text(json.dumps(info, indent=2))
    x1, y1, x2, y2 = map(round, best["bbox"])
    overlay = image.copy()
    cv2.rectangle(overlay, (x1, y1), (x2, y2), (100, 245, 140), 2)
    cv2.putText(overlay, f"box {best['confidence']:.2f}", (x1, max(20, y1 - 9)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (100, 245, 140), 2, cv2.LINE_AA)
    cv2.imwrite(str(output / "detection.png"), overlay)
    return info
