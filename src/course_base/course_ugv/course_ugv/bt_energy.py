#!/usr/bin/env python3
"""Lab14 mainline extension: low battery -> dock -> charge -> exact checkpoint.

BatteryState is a separate input. The supplied sim_battery node is an explicitly
simulated battery fault/charging profile, not a physical battery measurement.
"""
import json
import math
import time

import py_trees as pt
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String

from course_ugv.bt_park import Leaf, ParkBT, Status, run_node


class LowBattery(Leaf):
    def update(self):
        n = self.node
        if self.bb.energy_active:
            return Status.SUCCESS  # Resume a latched energy recovery after higher-priority preemption.
        if n.bb.battery_percentage > n.config['low_threshold']:
            return Status.FAILURE
        # Snapshot before any action is canceled or any pointer can advance.
        self.bb.energy_checkpoint = dict(waypoint_index=self.bb.waypoint_index,
                                         patrol_done=self.bb.patrol_done,
                                         interrupted_state=n.state,
                                         role=n.navigation.task['role'] if n.navigation.task else None)
        self.bb.energy_active = True
        n.pending = None
        n.state = 'LOW_BATTERY_RETURN'
        n.energy_event('low_battery_selected', battery_stamp=n.battery_stamp,
                       checkpoint=self.bb.energy_checkpoint)
        return Status.SUCCESS


class DockForCharge(Leaf):
    def initialise(self):
        self.phase = 'cancel_previous'
        self.node.navigation.cancel()

    def update(self):
        n = self.node
        nav = n.navigation
        if self.phase == 'cancel_previous':
            if nav.task is not None:
                if nav.poll() == 'running':
                    return Status.RUNNING
                n.energy_event('previous_action_terminal', result=nav.consume())
            nav.start('dock', n.config['home_pose'])
            n.energy_event('dock_goal_sent', goal=n.config['home_pose'])
            self.phase = 'docking'
        result = nav.poll()
        if result == 'running':
            return Status.RUNNING
        result = nav.consume()
        n.energy_event('dock_result', result=result)
        if result != 'succeeded':
            raise RuntimeError(f'Dock navigation failed: {result}; checkpoint retained')
        pose = n._robot_pose()
        if pose is None or math.hypot(pose[0]-n.config['home_pose'][0], pose[1]-n.config['home_pose'][1]) > n.config['dock_tolerance']:
            raise RuntimeError('Nav2 finished but fresh TF is outside dock tolerance')
        n.state = 'CHARGING'
        n.charge_pub.publish(Bool(data=True))
        n.energy_event('charging_started', robot_pose=list(pose))
        return Status.SUCCESS

    def terminate(self, new_status):
        if (new_status == Status.INVALID and self.status == Status.RUNNING
                and self.node.navigation.task is not None
                and self.node.navigation.task['role'] == 'dock'):
            self.node.navigation.cancel()


class ChargeAndResume(Leaf):
    def initialise(self):
        self.deadline = time.monotonic()+self.node.config['charge_timeout']

    def update(self):
        n = self.node
        checkpoint = self.bb.energy_checkpoint
        # Fail rather than silently skipping a task if any other code changes it.
        if (self.bb.waypoint_index != checkpoint['waypoint_index']
                or self.bb.patrol_done != checkpoint['patrol_done']):
            raise RuntimeError('Patrol checkpoint changed while charging')
        if self.bb.battery_percentage >= n.config['resume_threshold']:
            n.charge_pub.publish(Bool(data=False))
            self.bb.energy_active = False
            self.bb.energy_recoveries += 1
            self.bb.targets = None
            self.bb.anomaly_active = False
            n.pending = None
            n.state = 'RETURN_HOME' if self.bb.patrol_done else 'PATROL'
            n.energy_event('energy_resume', checkpoint=checkpoint)
            return Status.SUCCESS
        if time.monotonic() > self.deadline:
            raise RuntimeError('Charging timed out; mission will not resume with low battery')
        return Status.RUNNING


class EnergyBT(ParkBT):
    blackboard_keys = ParkBT.blackboard_keys + ['battery_percentage', 'energy_active',
                                               'energy_checkpoint', 'energy_recoveries']

    def __init__(self, node_name='bt_energy'):
        super().__init__(node_name)
        defaults = dict(low_threshold=.3, resume_threshold=.8, battery_max_age=1.5,
                        charge_timeout=30., dock_tolerance=.35)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
            self.config[name] = float(self.get_parameter(name).value)
        if not 0 < self.config['low_threshold'] < self.config['resume_threshold'] <= 1:
            raise ValueError('Require 0 < low_threshold < resume_threshold <= 1')
        for key in ['battery_max_age', 'charge_timeout', 'dock_tolerance']:
            if not math.isfinite(self.config[key]) or self.config[key] <= 0:
                raise ValueError(f'{key} must be positive and finite')
        self.bb.battery_percentage = None
        self.bb.energy_active = False
        self.bb.energy_checkpoint = None
        self.bb.energy_recoveries = 0
        self.battery_received = None
        self.battery_stamp = None
        durable = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.energy_pub = self.create_publisher(String, '/energy_events', durable)
        self.charge_pub = self.create_publisher(Bool, '/charging_request',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.charge_pub.publish(Bool(data=False))
        self.battery_sub = self.create_subscription(BatteryState, '/battery_state', self._on_battery, 10)
        self.energy_log = (self.artifacts/'energy_events.jsonl').open('w') if self.artifacts else None
        # Reparent existing branches, preserving Lab13 code and priority order.
        branches = list(self.root.children)
        self.root.remove_all_children()
        self.root = pt.composites.Selector('EnergyRoot', memory=False, children=[
            pt.composites.Sequence('EnergyRecovery', memory=True, children=[
                LowBattery('LowBattery', self), DockForCharge('DockForCharge', self),
                ChargeAndResume('ChargeAndResume', self)]), *branches])
        self.tree = pt.trees.BehaviourTree(self.root)
        self.tree.visitors.append(self.visitor)
        self.tree.setup()

    def _on_battery(self, message):
        percent = float(message.percentage)
        stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
        age = self.get_clock().now().nanoseconds/1e9-stamp
        if (not message.present or not math.isfinite(percent) or not 0 <= percent <= 1
                or not -.2 <= age <= self.config['battery_max_age']):
            return
        self.bb.battery_percentage = percent
        self.battery_stamp = stamp
        self.battery_received = time.monotonic()

    def prepare_mission(self):
        end = time.monotonic()+5.
        while rclpy.ok() and self.battery_received is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.05)
        if not rclpy.ok():
            raise ExternalShutdownException()
        self.before_tick()

    def before_tick(self):
        if (self.battery_received is None
                or time.monotonic()-self.battery_received > self.config['battery_max_age']):
            self.navigation.cancel()
            self.energy_event('battery_unavailable')
            raise RuntimeError('Battery data missing or stale; stop mission and cancel action')

    def energy_event(self, event, **extra):
        payload = dict(event=event, state=self.state,
                       stamp=self.get_clock().now().nanoseconds/1e9,
                       wall_stamp=time.time(), battery_percentage=self.bb.battery_percentage,
                       waypoint_index=self.bb.waypoint_index,
                       recoveries=self.bb.energy_recoveries, **extra)
        encoded = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        self.energy_pub.publish(String(data=encoded))
        self.get_logger().info('[ENERGY] '+encoded)
        if self.energy_log:
            self.energy_log.write(encoded+'\n')
            self.energy_log.flush()
        self._event(event, battery_percentage=self.bb.battery_percentage)

    def destroy_node(self):
        if getattr(self, 'energy_log', None):
            self.energy_log.close()
        super().destroy_node()


def main(args=None):
    run_node(EnergyBT, args)


if __name__ == '__main__':
    main()
