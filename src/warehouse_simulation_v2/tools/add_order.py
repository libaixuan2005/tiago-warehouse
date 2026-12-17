"""Send a live order after a dispatch, optionally repeating the same ID for validation."""
import argparse
import json
import time
import rclpy
from std_msgs.msg import String


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('order_id')
    parser.add_argument('zone',choices=['A','B','C'])
    parser.add_argument('--after-assignment',action='store_true')
    parser.add_argument('--duplicate',action='store_true')
    args=parser.parse_args()
    rclpy.init()
    node=rclpy.create_node('warehouse_add_order')
    pub=node.create_publisher(String,'/warehouse/v2/orders',10)
    assigned=[]
    def event(msg):
        record=json.loads(msg.data)
        if record['phase']=='ASSIGNED':
            assigned.append(record['sim_s'])
    node.create_subscription(String,'/warehouse/v2/events',event,40)
    try:
        deadline=time.monotonic()+420
        while not pub.get_subscription_count() or (args.after_assignment and not assigned):
            if time.monotonic()>deadline:
                raise TimeoutError('没有正在接单的车队')
            rclpy.spin_once(node,timeout_sec=.5)
        for _ in range(2 if args.duplicate else 1):
            data=json.dumps(dict(id=args.order_id,zone=args.zone))
            pub.publish(String(data=data))
            print('published',data,flush=True)
            time.sleep(.5)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
