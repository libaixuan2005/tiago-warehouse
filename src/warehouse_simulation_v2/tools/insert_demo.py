#!/usr/bin/env python3
"""Submit two ordinary ROS orders to an online B-only run after grasping starts."""
import argparse
import json
import time

import rclpy
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--retry', action='store_true', help='重复发送第一单以验证去重')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('warehouse_order_demo')
    pub = node.create_publisher(String, '/warehouse/v2/orders', 10)
    events = []

    def receive(msg):
        event = json.loads(msg.data)
        events.append(event)
        if event['phase'] in ('PICK', 'ORDER_REJECTED', 'ORDER_PLANNED', 'ASSIGNED'):
            print(msg.data, flush=True)

    node.create_subscription(String, '/warehouse/v2/events', receive, 50)

    def wait(check, seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if any(check(e) for e in events):
                return
            if any(e['phase'] in ('FAILED', 'MISSION_DONE', 'ORDERS_CLOSED') for e in events):
                break
        raise RuntimeError('未等到预期事件，请检查在线模式、初始订单和 ROS_DOMAIN_ID')

    def send(zone):
        pub.publish(String(data=json.dumps({'id': 'demo-'+zone, 'zone': zone})))

    try:
        wait(lambda e: e['phase'] == 'ASSIGNED', 480)
        initial = next(e['orders'] for e in events if e['phase'] == 'ASSIGNED')
        if [z for s, z in initial.values()] != ['B']:
            raise RuntimeError('此演示需要 zones:=B')
        wait(lambda e: e['phase'] == 'PICK' and pub.get_subscription_count() > 0, 180)
        send('A')
        wait(lambda e: e['phase'] == 'ORDER_PLANNED' and e['zone'] == 'A', 15)
        if args.retry:
            send('A')
            wait(lambda e: e['phase'] == 'ORDER_REJECTED' and e.get('order_id') == 'demo-A', 10)
        time.sleep(2)
        send('C')
        wait(lambda e: e['phase'] == 'ORDER_PLANNED' and e['zone'] == 'C', 15)
        wait(lambda e: e['phase'] == 'ASSIGNED' and
             {z for s, z in e['orders'].values()} == {'A', 'C'}, 30)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
