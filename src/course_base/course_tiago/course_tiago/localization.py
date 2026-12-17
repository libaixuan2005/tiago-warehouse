"""Known-map laser ICP corrects wheel odometry; no simulator state input."""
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

from .navigation import wrap
from .ros_io import RobotIO


def rotation(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s],[s,c]])


def features(cfg):
    rectangles=[list(v) for v in cfg['obstacles']]
    dx,dy,_=cfg['table_size']
    for x,y in cfg['tables'].values():
        for sx,sy in [(-1,-1),(-1,1),(1,-1),(1,1)]:
            rectangles.append([x+sx*(dx/2-.04),y+sy*(dy/2-.04),.04,.04])
    points=[]
    for x,y,dx,dy in rectangles:
        for a,b in [((x-dx/2,y-dy/2),(x+dx/2,y-dy/2)),((x-dx/2,y+dy/2),(x+dx/2,y+dy/2)),
                    ((x-dx/2,y-dy/2),(x-dx/2,y+dy/2)),((x+dx/2,y-dy/2),(x+dx/2,y+dy/2))]:
            points.extend(np.linspace(a,b,max(4,int(math.dist(a,b)/.008)+1)))
    return np.array(points)


def match_scan(points,prediction,tree,map_points):
    pose=np.array(prediction,dtype=float)
    count=0;rmse=1.
    for _ in range(15):
        transformed=points@rotation(pose[2]).T+pose[:2]
        distances,indices=tree.query(transformed)
        valid=distances<.18
        if valid.sum()<8:return pose,False,1.
        threshold=max(.025,float(np.quantile(distances[valid],.85)))
        valid&=distances<=threshold
        source=transformed[valid];target=map_points[indices[valid]]
        a=source.mean(axis=0);b=target.mean(axis=0)
        u,_,vt=np.linalg.svd((source-a).T@(target-b))
        matrix=vt.T@u.T
        if np.linalg.det(matrix)<0:
            vt[-1,:]*=-1;matrix=vt.T@u.T
        delta=math.atan2(matrix[1,0],matrix[0,0])
        translation=b-matrix@a
        pose[:2]=matrix@pose[:2]+translation;pose[2]=wrap(pose[2]+delta)
        count=int(valid.sum());rmse=float(np.sqrt(np.mean(distances[valid]**2)))
        if abs(delta)<1e-4 and np.linalg.norm(translation)<1e-4:break
    valid=count>=8 and rmse<.055 and np.linalg.norm(pose[:2]-prediction[:2])<.22 and abs(wrap(pose[2]-prediction[2]))<.30
    return pose,bool(valid),rmse


def wheel_pose(message):
    p=message.pose.pose;q=p.orientation
    return np.array([p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])


def main():
    rclpy.init();io=RobotIO('course_laser_localization')
    cfg=yaml.safe_load((Path(get_package_share_directory('course_tiago'))/'config/scene.yaml').read_text())
    map_points=features(cfg);tree=cKDTree(map_points)
    broadcaster=TransformBroadcaster(io);publisher=io.create_publisher(Odometry,'/course/localization',10)
    pose=np.zeros(3);last_wheel=None;last_scan=None
    try:
        io.wait(lambda:io.scan is not None and io.odom is not None,60)
        while rclpy.ok():
            scan=io.scan;stamp=(scan.header.stamp.sec,scan.header.stamp.nanosec)
            if stamp==last_scan:time.sleep(.02);continue
            wheel=wheel_pose(io.odom)
            if last_wheel is not None:
                local=rotation(-last_wheel[2])@(wheel[:2]-last_wheel[:2])
                pose[:2]+=rotation(pose[2])@local
                pose[2]=wrap(pose[2]+wrap(wheel[2]-last_wheel[2]))
            last_wheel=wheel;last_scan=stamp
            ranges=np.array(scan.ranges);angles=scan.angle_min+np.arange(len(ranges))*scan.angle_increment
            valid=np.isfinite(ranges)&(ranges>.10)&(ranges<5.)
            points=np.stack((ranges[valid]*np.cos(angles[valid])+.202,ranges[valid]*np.sin(angles[valid])),axis=1)
            points=points[np.linalg.norm(points,axis=1)>.30]
            candidate,good,rmse=match_scan(points,pose,tree,map_points)
            if good:pose=candidate
            now=io.get_clock().now().to_msg()
            correction_yaw=wrap(pose[2]-wheel[2]);translation=pose[:2]-rotation(correction_yaw)@wheel[:2]
            tf=TransformStamped();tf.header.frame_id='course_map';tf.child_frame_id='odom';tf.header.stamp=now
            tf.transform.translation.x=float(translation[0]);tf.transform.translation.y=float(translation[1])
            tf.transform.rotation.z=math.sin(correction_yaw/2);tf.transform.rotation.w=math.cos(correction_yaw/2)
            broadcaster.sendTransform(tf)
            message=Odometry();message.header.frame_id='course_map';message.child_frame_id='base_footprint';message.header.stamp=now
            message.pose.pose.position.x=float(pose[0]);message.pose.pose.position.y=float(pose[1])
            message.pose.pose.orientation.z=math.sin(pose[2]/2);message.pose.pose.orientation.w=math.cos(pose[2]/2)
            message.pose.covariance[0]=rmse**2 if good else 1.
            publisher.publish(message)
            if not good:io.get_logger().warning(f'Laser match rejected, rmse={rmse:.3f}',throttle_duration_sec=3)
            time.sleep(.04)
    except KeyboardInterrupt:pass
    finally:io.close();rclpy.shutdown()
