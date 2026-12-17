#!/usr/bin/env python3
"""Run one isolated headless fleet trial and save results and optional real camera video."""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def stop(process):
    if process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        process.send_signal(signal.SIGTERM)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robots", type=int, choices=(1, 3), default=3)
    parser.add_argument("--domain", type=int, required=True)
    parser.add_argument("--seed", default="42")
    parser.add_argument("--orders", default="shelf1:C,shelf2:A,shelf5:B")
    parser.add_argument("--fault-start", type=float, default=-1.0)
    parser.add_argument("--timeout", type=float, default=960.0)
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    trial_prefix = f"fleet{args.robots}_{args.seed}_"
    output = Path(tempfile.mkdtemp(prefix=trial_prefix, dir=args.output.resolve()))
    print(output, flush=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain),
                      GAZEBO_MASTER_URI=f"http://127.0.0.1:{11400 + args.domain}",
                      ROS_LOG_DIR=str(output))
    command = ["ros2", "launch", "warehouse_simulation", "fleet.launch.py", "gui:=false",
               f"robots:={args.robots}", f"box_seed:={args.seed}", f"orders:={args.orders}",
               f"fault_start:={args.fault_start}", f"overhead:={str(args.record).lower()}"]
    (output / "config.json").write_text(json.dumps(dict(command=command, fault=args.fault_start,
                                                        seed=args.seed), indent=2))
    rclpy.init(args=[])
    node = rclpy.create_node("experiment_observer")
    bridge = CvBridge()
    writer = None
    frames = 0
    last = {}

    def image(message):
        nonlocal writer, frames
        if writer is None:
            writer = cv2.VideoWriter(str(output / "overhead.mp4"), cv2.VideoWriter_fourcc(*"mp4v"),
                                     8.0, (message.width, message.height))
            if not writer.isOpened():
                raise RuntimeError("Cannot open camera video output")
        writer.write(bridge.imgmsg_to_cv2(message, "bgr8"))
        frames += 1

    def position(message, robot, trace):
        stamp = message.header.stamp
        seconds = stamp.sec + stamp.nanosec * 1e-9
        if seconds - last.get(robot, -1) < 0.18:
            return
        last[robot] = seconds
        p = message.pose.position
        trace.writerow((seconds, robot, p.x, p.y))

    if args.record:
        node.create_subscription(Image, "/warehouse_video/overhead/image_raw",
                                 image, qos_profile_sensor_data)
    try:
        with (output / "launch.txt").open("w") as logs, (output / "poses.csv").open("w") as poses:
            trace = csv.writer(poses)
            trace.writerow(("sim_s", "robot", "x", "y"))
            for i in range(1, args.robots + 1):
                robot = f"robot{i}"
                node.create_subscription(
                    PoseStamped, f"/warehouse/{robot}/pose",
                    lambda msg, r=robot: position(msg, r, trace), qos_profile_sensor_data)
            process = subprocess.Popen(command, stdout=logs, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            try:
                deadline = time.monotonic() + args.timeout
                while time.monotonic() < deadline and process.poll() is None:
                    rclpy.spin_once(node, timeout_sec=0.25)
                    files = list(output.glob("*/summary.json"))
                    if files and '"phase": "FLEET_DONE"' in files[0].with_name(
                            "events.jsonl").read_text():
                        result = json.loads(files[0].read_text())
                        (output / "result.json").write_text(json.dumps(result, indent=2))
                        print(json.dumps(result), flush=True)
                        return 0 if result["success"] and (frames > 0 or not args.record) else 1
                raise RuntimeError(f"Trial ended without a summary, see {output / 'launch.txt'}")
            finally:
                stop(process)
    finally:
        if writer is not None:
            writer.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
