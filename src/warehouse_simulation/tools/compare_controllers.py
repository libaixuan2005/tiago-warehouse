#!/usr/bin/env python3
"""Measure the same unseen navigation legs with rule or imitation speeds."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

from geometry_msgs.msg import PoseStamped
import rclpy
from std_msgs.msg import String

from run_experiment import stop


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("controller", choices=("rule", "imitation"))
    parser.add_argument("--domain", type=int, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix=args.controller + "_", dir=args.output.resolve()))
    print(output, flush=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain),
                      GAZEBO_MASTER_URI=f"http://127.0.0.1:{11400 + args.domain}",
                      ROS_LOG_DIR=str(output))
    rclpy.init(args=[])
    node = rclpy.create_node("controller_benchmark")
    stamp = None
    status = ""
    phases = []

    def pose(message):
        nonlocal stamp
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def update(message):
        nonlocal status
        status = message.data
        phases.append(status)

    node.create_subscription(PoseStamped, "/warehouse/pose", pose, 1)
    node.create_subscription(String, "/warehouse/navigation", update, 12)
    goal = node.create_publisher(String, "/warehouse/goal", 2)

    def wait_for(condition, limit):
        deadline = time.monotonic() + limit
        while time.monotonic() < deadline and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.15)
            if condition():
                return True
        return False

    cases = []
    with (output / "launch.txt").open("w") as log:
        command = ["ros2", "launch", "warehouse_simulation", "navigation.launch.py",
                   "target:=idle", "gui:=false", f"controller:={args.controller}"]
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            if not wait_for(lambda: stamp is not None and goal.get_subscription_count(), 75):
                raise RuntimeError("Navigation not ready")
            for target in ("shelf4", "shelf3", "home"):
                start = stamp
                phases.clear()
                status = ""
                goal.publish(String(data=target))
                ended = wait_for(lambda: status.startswith((f"ARRIVED {target}", "FAILED")), 240)
                success = ended and status.startswith(f"ARRIVED {target}")
                cases.append(dict(target=target, arrived=success,
                                  duration_sim_s=round(stamp - start, 3), terminal=status,
                                  blocked=sum(p.startswith("BLOCKED") for p in phases)))
                if not success:
                    break
            result = dict(controller=args.controller, cases=cases,
                          arrived=sum(case["arrived"] for case in cases), planned=3)
            (output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
            print(json.dumps(result), flush=True)
            return 0 if result["arrived"] == 3 else 1
        finally:
            stop(process)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
