#!/usr/bin/env python3
"""Visit known shelf docks, report a vision detection, and await operator input."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from course_warehouse.io import FleetIO
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from box_vision import NoTarget, locate
from warehouse_map import WarehouseMap


class PatrolIO(FleetIO):
    def scope(self, topic):
        if topic in ("/report", "/patrol/command"):
            return topic
        return super().scope(topic)


class Patrol:
    def __init__(self, io):
        self.io = io
        self.folder = Path(io.declare_parameter("run_dir", "").value)
        self.search = io.declare_parameter("search", False).value
        world = WarehouseMap(Path(get_package_share_directory("warehouse_simulation")))
        self.shelves = world.cfg["shelves"]
        text = io.declare_parameter("route", "").value
        self.route = [station.strip().lower() for station in text.split(",")]
        if not all(station in self.shelves for station in self.route):
            raise ValueError("巡逻路线只接受逗号分隔的已知货架")
        self.goal = io.create_publisher(String, "/warehouse/goal", 1)
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = io.create_publisher(String, "/warehouse/patrol/status", qos)
        self.reports = io.create_publisher(String, "/report", qos)
        self.navigation = ""
        self.awaiting = False
        self.command = None
        self.arrivals = []
        self.reported = set()
        io.create_subscription(String, "/warehouse/navigation", self.on_navigation, 10)
        io.create_subscription(String, "/patrol/command", self.on_command, 10)

    def on_navigation(self, message):
        self.navigation = message.data

    def on_command(self, message):
        command = message.data.strip().lower()
        if self.awaiting and command in ("continue", "home") and self.command is None:
            self.command = command

    def record(self, phase, **fields):
        stamp = self.io.get_clock().now().to_msg()
        event = dict(phase=phase, stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec), **fields)
        line = json.dumps(event, ensure_ascii=False)
        with (self.folder / "patrol.jsonl").open("a", encoding="utf-8") as stream:
            print(line, file=stream)
        self.status.publish(String(data=line))
        self.io.get_logger().info(line)

    def drive(self, station):
        self.navigation = ""
        self.record("NAVIGATE", station=station)
        self.goal.publish(String(data=station))

        def arrived():
            phase, *arguments = self.navigation.split() or [""]
            if phase in ("FAILED", "IDLE"):
                raise RuntimeError(self.navigation)
            return phase == "ARRIVED" and arguments[:1] == [station]

        self.io.wait(arrived, 180, f"巡逻到达 {station}")
        self.arrivals.append(station)
        self.record("ARRIVED", station=station)

    def observe(self, station, index):
        output = self.folder / f"{index:02d}_{station}"
        output.mkdir()
        try:
            observation = locate(self.io, self.shelves[station], output)
        except NoTarget:
            self.record("NO_TARGET", station=station)
            return None
        if station in self.reported:
            return None
        self.reported.add(station)
        x, y, z = observation["position"]
        stamp = self.io.get_clock().now().to_msg()
        report = dict(robot=self.io.robot, category="box", station=station,
                      frame_id="course_map", x=x, y=y, z=z,
                      stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec),
                      confidence=observation["confidence"])
        if self.search:
            self.reports.publish(String(data=json.dumps(report)))
            self.record("SEARCH_DONE", target_found=True, report=report, visited=self.arrivals)
            return "found"
        self.command = None
        self.awaiting = True
        self.record("WAIT_COMMAND", report=report)
        self.reports.publish(String(data=json.dumps(report)))
        try:
            # 时限同时保留无人值守巡逻和用户手动决定的入口。
            self.io.wait(lambda: self.command is not None, 180, "继续或返航命令")
            return self.command
        finally:
            self.awaiting = False

    def run(self):
        self.io.wait(lambda: self.goal.get_subscription_count()
                     and self.io.count_publishers("/warehouse/navigation"), 60, "导航接口")
        for index, station in enumerate(self.route, 1):
            self.drive(station)
            action = self.observe(station, index)
            if action == "found":
                return
            if action == "home":
                break
        self.drive("home")
        if self.search:
            self.record("SEARCH_DONE", target_found=False, visited=self.arrivals)
        else:
            self.record("PATROL_DONE", visited=self.arrivals, reported=sorted(self.reported))

    def stop(self):
        self.goal.publish(String(data="stop"))
        self.io.stop()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    io = PatrolIO("robot1", "patrol")
    patrol = None
    try:
        patrol = Patrol(io)
        patrol.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if rclpy.ok():
            if patrol:
                patrol.record("FAILED", reason=str(exc))
            io.get_logger().error(str(exc))
        return 1
    finally:
        if rclpy.ok() and patrol:
            patrol.stop()
        io.close()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
