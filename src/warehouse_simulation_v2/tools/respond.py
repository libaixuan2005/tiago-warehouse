"""Respond to real patrol reports for the repeatable operator interaction test."""
import argparse
import json
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('decision',choices=['继续','返航'])
    args=parser.parse_args()
    rclpy.init()
    node=rclpy.create_node('patrol_operator')
    pub=node.create_publisher(String,'/warehouse/v2/control',10)
    def respond(msg):
        report=json.loads(msg.data)
        if report['category']=='box':
            print(report,flush=True)
            time.sleep(.6)
            pub.publish(String(data=args.decision))
    node.create_subscription(String,'/report',respond,
                             QoSProfile(depth=20,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end=time.monotonic()+360
    seen=False
    try:
        while time.monotonic()<end and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.5)
            if node.count_publishers('/report'):
                seen=True
            elif seen:
                break
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
