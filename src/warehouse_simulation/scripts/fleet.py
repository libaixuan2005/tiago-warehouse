#!/usr/bin/env python3
"""Run three independent visual deliveries with shared route reservations."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
from course_warehouse.io import FleetIO
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String

from delivery import Delivery
from delivery_scene import ROBOT_STARTS, parse_orders
from dispatch import assign, Reservations
from warehouse_map import WarehouseMap


class FleetDelivery(Delivery):
    def __init__(self, io, assignment, fleet):
        self.fleet = fleet
        super().__init__(io, assignment)
        self.arm.released_items = fleet.released_items

    def drive(self, station, carrying=False, path=None):
        route = self.fleet.traffic.reserve(self.io.robot, station)
        super().drive(station, carrying=carrying, path=route)
        self.fleet.traffic.arrived(self.io.robot)

    def event(self, phase, **fields):
        super().event(phase, **fields)
        self.fleet.record(phase, robot=self.io.robot, **fields)


class Fleet(Node):
    def __init__(self):
        super().__init__('warehouse_fleet')
        self.orders = self.declare_parameter('orders', '').value
        self.folder = Path(self.declare_parameter('run_dir', '').value)
        count = self.declare_parameter('robots', 3).value
        self.robots = tuple(ROBOT_STARTS)[:count]
        self.fault_start = self.declare_parameter('fault_start', -1.0).value
        self.fault_duration = self.declare_parameter('fault_duration', 8.0).value
        invalid_fault = self.fault_start >= 0 and (count != 3 or self.fault_duration <= 0)
        if count not in (1, 3) or invalid_fault:
            raise ValueError('故障注入需要三台车和大于零的中断时长')
        self.batch_stamp = None
        self.injecting = False
        self.allowed = False
        self.released_items = {}
        self.world = WarehouseMap(Path(get_package_share_directory('warehouse_simulation')))
        self.lock = threading.Lock()
        self.start = time.monotonic()
        self.metrics_start = self.metrics_end = None
        self.status = self.create_publisher(String, '/warehouse/fleet/status', 20)
        self.traffic = Reservations(self.world, self.robots, self.record)
        self.permit = self.create_publisher(Bool, '/warehouse/fleet/permit', 1)
        self.create_timer(0.15, self.publish_permit)
        for robot in self.robots:
            self.create_subscription(PoseStamped, f'/warehouse/{robot}/pose',
                                     lambda msg, r=robot: self.pose(r, msg), 1)
            self.create_subscription(String, f'/warehouse/{robot}/navigation',
                                     lambda msg, r=robot: self.navigation(r, msg), 10)
        self.create_subscription(String, '/warehouse_sim/contact_metrics', self.contacts, 10)

    def pose(self, robot, msg):
        if robot == 'robot2' and self.injecting:
            return
        p = msg.pose.position
        age = (self.get_clock().now().nanoseconds * 1e-9 - msg.header.stamp.sec
               - msg.header.stamp.nanosec * 1e-9)
        if msg.header.frame_id == 'course_map' and -0.1 <= age < 2 and all(
                math.isfinite(n) for n in (p.x, p.y)):
            self.traffic.update(robot, (p.x, p.y))

    def navigation(self, robot, msg):
        phase = msg.data.split()[0]
        if phase in ('LINK_WAIT', 'LINK_STOPPED', 'LINK_RESUMED'):
            self.record(phase, robot=robot, navigation=msg.data)

    def publish_permit(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        elapsed = now - self.batch_stamp if self.batch_stamp is not None else -1.0
        injecting = (self.fault_start >= 0 and
                     self.fault_start <= elapsed < self.fault_start + self.fault_duration)
        if injecting != self.injecting:
            self.injecting = injecting
            self.record('POSE_DROP_START' if injecting else 'POSE_DROP_END', robot='robot2')
        with self.traffic.condition:
            if self.traffic.paused != injecting:
                self.traffic.paused = injecting
                self.traffic.condition.notify_all()
            allowed = not injecting and self.traffic.fresh() and not self.traffic.closed
        if allowed != self.allowed:
            self.allowed = allowed
            self.record('MOTION_PERMITTED' if allowed else 'MOTION_PAUSED')
        self.permit.publish(Bool(data=allowed))

    def contacts(self, msg):
        sample = json.loads(msg.data)
        with self.lock:
            if self.metrics_start is None:
                self.metrics_start = sample
            self.metrics_end = sample

    def record(self, phase, **fields):
        with self.lock:
            data = dict(phase=phase, elapsed_s=time.monotonic() - self.start,
                        sim_s=self.get_clock().now().nanoseconds * 1e-9, **fields)
            line = json.dumps(data, ensure_ascii=False, allow_nan=False)
            with (self.folder / 'events.jsonl').open('a') as stream:
                print(line, file=stream)
            self.status.publish(String(data=line))
            self.get_logger().info(line)

    def deliver(self, robot, order):
        folder = self.folder / robot if len(self.robots) == 3 else self.folder / robot / order[0]
        folder.mkdir(parents=True)
        io = FleetIO(robot, 'delivery')
        job = None
        try:
            job = FleetDelivery(io, (*order, folder), self)
            job.run()
            return dict(order=order, phase=job.phase)
        except Exception as exc:
            if job:
                job.goal.publish(String(data='stop'))
            io.stop()
            self.record('FAILED', robot=robot, reason=str(exc))
            return dict(order=order, phase='FAILED', reason=str(exc))
        finally:
            io.close()

    def run(self):
        with self.traffic.condition:
            if not self.traffic.condition.wait_for(self.traffic.fresh, timeout=90):
                raise RuntimeError('派单前未收到全部有效位姿')
            poses = {r: v[0] for r, v in self.traffic.poses.items()}
        batch_start = time.monotonic()
        self.batch_stamp = self.get_clock().now().nanoseconds * 1e-9
        with self.lock:
            self.metrics_start = self.metrics_end
        if len(self.robots) == 3:
            orders, costs = assign(self.world, poses, self.orders)
            self.record('ASSIGNED', orders=orders, costs={
                r: {s: c if math.isfinite(c) else None for s, c in row.items()}
                for r, row in costs.items()})
            with ThreadPoolExecutor(max_workers=3) as pool:
                jobs = {r: pool.submit(self.deliver, r, task) for r, task in orders.items()}
                results = {r: job.result() for r, job in jobs.items()}
        else:
            orders = list(parse_orders(self.orders).items())
            self.record('ASSIGNED', orders={'robot1': orders})
            results = {}
            for order in orders:
                result = self.deliver('robot1', order)
                results[f'robot1/{order[0]}'] = result
                if result['phase'] == 'FAILED':
                    break
        count = sum(item['phase'] == 'DELIVERED' for item in results.values())
        with self.lock:
            first, last = self.metrics_start or {}, self.metrics_end or {}
            contacts = {k: last[k] - first[k] if k in first and k in last else None
                        for k in ('robot_collision_events', 'static_obstacle_collision_events',
                                  'robot_contact_steps')}
        report = dict(success=count == 3, delivered_count=count, results=results,
                      robots=len(self.robots), contacts=contacts,
                      elapsed_s=time.monotonic() - self.start,
                      batch_wall_s=time.monotonic() - batch_start,
                      batch_sim_s=self.get_clock().now().nanoseconds * 1e-9 - self.batch_stamp)
        (self.folder / 'summary.json').write_text(json.dumps(report, indent=2))
        self.record('FLEET_DONE', **{k: v for k, v in report.items() if k != 'elapsed_s'})


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    fleet = Fleet()
    executor = SingleThreadedExecutor()
    executor.add_node(fleet)
    worker = threading.Thread(target=executor.spin)
    worker.start()
    try:
        fleet.run()
    finally:
        fleet.traffic.cancel()
        executor.shutdown()
        worker.join()
        fleet.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
