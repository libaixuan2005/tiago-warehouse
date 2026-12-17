#!/usr/bin/env python3
"""Explicit simulation-only battery fault and charging profile for Lab14.

Nominal: 95% throughout. Low-battery scenario: one deterministic drop to 25%
after measured odometry distance, charge at configured rate only when the BT
requests charging AND a fresh map TF places the robot at the charging station.
This is a controlled fault experiment, not an electrochemical battery model.
"""
import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


class SimBattery(Node):
    def __init__(self):
        super().__init__('sim_battery')
        defaults = dict(scenario='low_battery', trigger_distance=1., low_percentage=.25,
                        charge_rate=.15, station_pose=[-1.986, -.510, .00958],
                        station_radius=.35)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.config = {key: self.get_parameter(key).value for key in defaults}
        if self.config['scenario'] not in ('nominal', 'low_battery'):
            raise ValueError('scenario must be nominal or low_battery')
        for key in ['trigger_distance', 'charge_rate', 'station_radius']:
            if not math.isfinite(self.config[key]) or self.config[key] <= 0:
                raise ValueError(f'{key} must be positive and finite')
        if not 0 < self.config['low_percentage'] < .3:
            raise ValueError('low_percentage must be between 0 and .3 for this demo')
        if len(self.config['station_pose']) != 3 or not all(math.isfinite(v) for v in self.config['station_pose']):
            raise ValueError('station_pose must contain three finite values')
        self.percentage = .95
        self.distance = 0.
        self.previous_position = None
        self.triggered = False
        self.charge_requested = False
        self.last_tick = time.monotonic()
        self.pub = self.create_publisher(BatteryState, '/battery_state', 10)
        durable = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.events = self.create_publisher(String, '/battery_sim_events', durable)
        self.charge_sub = self.create_subscription(Bool, '/charging_request', self.on_charge,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.timer = self.create_timer(.1, self.tick)
        self.get_logger().info('SIMULATED BATTERY ONLY: '+json.dumps(self.config))

    def on_charge(self, message):
        self.charge_requested = message.data

    def on_odom(self, message):
        p = message.pose.pose.position
        current = (p.x, p.y)
        if not all(math.isfinite(v) for v in current):
            return
        if self.previous_position:
            delta = math.hypot(current[0]-self.previous_position[0], current[1]-self.previous_position[1])
            if delta < .5:  # reject odometry reset/jump, not counted as travel
                self.distance += delta
        self.previous_position = current

    def at_station(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return False
        stamp = t.header.stamp.sec+t.header.stamp.nanosec/1e9
        if abs(self.get_clock().now().nanoseconds/1e9-stamp) > 2.:
            return False
        p = t.transform.translation
        return math.hypot(p.x-self.config['station_pose'][0], p.y-self.config['station_pose'][1]) <= self.config['station_radius']

    def tick(self):
        now = time.monotonic()
        dt = min(.5, now-self.last_tick)
        self.last_tick = now
        fault = (not self.triggered and self.config['scenario'] == 'low_battery'
                 and self.distance >= self.config['trigger_distance'])
        if fault:
            self.percentage = self.config['low_percentage']
            self.triggered = True
        charging = self.charge_requested and self.at_station()
        if charging:
            self.percentage = min(.95, self.percentage+self.config['charge_rate']*dt)
        message = BatteryState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_footprint'
        message.present = True
        message.percentage = float(self.percentage)
        message.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging
                                       else BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING)
        message.location = 'SIMULATED_LAB14_CONTROLLED_FAULT'
        published_wall = time.time()
        self.pub.publish(message)
        if fault:
            payload = dict(event='simulated_low_battery_injected', scenario=self.config['scenario'],
                           stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9,
                           wall_stamp=published_wall, distance=self.distance, percentage=self.percentage,
                           source='deterministic_simulated_fault_not_physical_battery')
            self.events.publish(String(data=json.dumps(payload)))
            self.get_logger().info(json.dumps(payload))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SimBattery()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
