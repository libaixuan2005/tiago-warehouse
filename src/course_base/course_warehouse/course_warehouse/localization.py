"""Per-robot laser-to-known-map ICP; no simulator pose subscriptions."""
import argparse
import math
from pathlib import Path
import time
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from scipy.spatial import cKDTree
from tf2_ros import TransformBroadcaster
from course_tiago.localization import features,match_scan,rotation,wheel_pose
from course_tiago.navigation import wrap
from .io import FleetIO


def map_features(cfg):
    source=dict(cfg,tables={**cfg['shelves'],**cfg['packing']})
    source['obstacles']=[*cfg['obstacles'],
       [-.65,3.75,7.5,.06],[-.65,-3.75,7.5,.06],[-4.25,0,.06,7.5],[2.95,0,.06,7.5],
       *[list(xy)+cfg['table_size'][:2] for xy in cfg['shelves'].values()]]
    return features(source)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--robot',required=True)
    args,ros=parser.parse_known_args();rclpy.init(args=ros);io=FleetIO(args.robot,'localizer')
    cfg=yaml.safe_load((Path(get_package_share_directory('course_warehouse'))/'config/warehouse.yaml').read_text())
    points_map=map_features(cfg);tree=cKDTree(points_map)
    pose=np.array(cfg['robots'][args.robot],dtype=float);last_wheel=None;last_scan=None
    broadcaster=TransformBroadcaster(io);publisher=io.create_publisher(Odometry,'/course/localization',10)
    try:
        io.wait(lambda:io.scan is not None and io.odom is not None,120)
        while rclpy.ok():
            scan=io.scan;stamp=(scan.header.stamp.sec,scan.header.stamp.nanosec)
            if stamp==last_scan:time.sleep(.025);continue
            wheel=wheel_pose(io.odom)
            if last_wheel is not None:
                pose[:2]+=rotation(pose[2])@rotation(-last_wheel[2])@(wheel[:2]-last_wheel[:2])
                pose[2]=wrap(pose[2]+wrap(wheel[2]-last_wheel[2]))
            last_wheel=wheel;last_scan=stamp
            ranges=np.array(scan.ranges);angles=scan.angle_min+np.arange(len(ranges))*scan.angle_increment
            good=np.isfinite(ranges)&(ranges>.10)&(ranges<8.)
            points=np.stack((ranges[good]*np.cos(angles[good])+.202,ranges[good]*np.sin(angles[good])),axis=1)
            points=points[np.linalg.norm(points,axis=1)>.38]
            candidate,good,rmse=match_scan(points,pose,tree,points_map)
            if good:pose=candidate
            now=io.get_clock().now().to_msg();yaw=wrap(pose[2]-wheel[2])
            xy=pose[:2]-rotation(yaw)@wheel[:2]
            tf=TransformStamped();tf.header.frame_id='course_map';tf.child_frame_id='odom';tf.header.stamp=now
            tf.transform.translation.x=float(xy[0]);tf.transform.translation.y=float(xy[1])
            tf.transform.rotation.z=math.sin(yaw/2);tf.transform.rotation.w=math.cos(yaw/2)
            broadcaster.sendTransform(tf)
            msg=Odometry();msg.header=tf.header;msg.child_frame_id='base_footprint'
            msg.pose.pose.position.x=float(pose[0]);msg.pose.pose.position.y=float(pose[1])
            msg.pose.pose.orientation.z=math.sin(pose[2]/2);msg.pose.pose.orientation.w=math.cos(pose[2]/2)
            msg.pose.covariance[0]=rmse*rmse if good else 1.;publisher.publish(msg)
            if not good:io.get_logger().warning(f'ICP rejected: {rmse:.3f}',throttle_duration_sec=4)
    except KeyboardInterrupt:pass
    finally:io.close();rclpy.shutdown()
