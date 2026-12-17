"""Optional passive Gazebo camera models and synchronized JPEG frames for the demo."""
from pathlib import Path
import argparse
import math
import xml.etree.ElementTree as ET
import time
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from gazebo_msgs.srv import SpawnEntity
from course_warehouse.world import camera

VIEWS={'pick5':(-.35,-2.1,1.95,.40,.86),'dropB':(-8.65,-1.85,1.87,.36,.82),
       'wide':(-1.0,-8.6,16.5,1.09,1.49)}


def main():
    p=argparse.ArgumentParser()
    p.add_argument('directory',type=Path)
    p.add_argument('--resume',action='store_true')
    args=p.parse_args()
    root=args.directory
    rclpy.init()
    node=rclpy.create_node('film_warehouse')
    client=node.create_client(SpawnEntity,'/spawn_entity')
    if not client.wait_for_service(timeout_sec=75):
        raise RuntimeError('Gazebo unavailable')
    def frame(msg,name):
        t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        rgb=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3]
        image=rgb.reshape(msg.height,msg.width,3)
        if msg.encoding=='rgb8':
            image=image[:,:,::-1]
        cv2.imwrite(str(root/name/f'{t:09.3f}.jpg'),image,[cv2.IMWRITE_JPEG_QUALITY,90])
    for name,(x,y,z,pitch,yaw) in VIEWS.items():
        (root/name).mkdir(exist_ok=True,parents=True)
        topic='/warehouse/v2/movie/'+name
        xml=ET.Element('sdf',version='1.6')
        camera(xml,name,'0 0 0 0 0 0',topic,width=960,height=540,rate=5)
        req=SpawnEntity.Request(name=name,xml=ET.tostring(xml,encoding='unicode'))
        pos=req.initial_pose.position
        pos.x,pos.y,pos.z=map(float,(x,y,z))
        q=req.initial_pose.orientation
        q.w=math.cos(yaw/2)*math.cos(pitch/2)
        q.x=-math.sin(yaw/2)*math.sin(pitch/2)
        q.y=math.cos(yaw/2)*math.sin(pitch/2)
        q.z=math.sin(yaw/2)*math.cos(pitch/2)
        node.create_subscription(Image,topic,lambda msg,k=name:frame(msg,k),qos_profile_sensor_data)
        if args.resume:
            continue
        f=client.call_async(req)
        rclpy.spin_until_future_complete(node,f,timeout_sec=12)
        print(name,f.result(),flush=True)
    end=time.monotonic()+1000
    while rclpy.ok() and time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.5)
        if not node.count_publishers('/clock'):
            break
    node.destroy_node()
    rclpy.try_shutdown()


if __name__=='__main__':
    main()
