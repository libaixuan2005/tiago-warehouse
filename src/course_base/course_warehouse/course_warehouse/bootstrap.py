import argparse
import time
import rclpy
from course_tiago.manipulation import Manipulator
from .description import HOME
from .io import FleetIO


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--robot',required=True)
    args,ros=parser.parse_known_args();rclpy.init(args=ros);io=FleetIO(args.robot,'bootstrap')
    try:
        io.wait(lambda:io.joints is not None,90)
        arm=Manipulator(io)
        arm.trajectory('arm_controller',[f'arm_{i}_joint' for i in range(1,8)],HOME,4.)
        arm.trajectory('torso_controller',['torso_lift_joint'],[.15],2.)
        arm.head(0.,-.65);arm.gripper(.09)
        io.get_logger().info('READY: seven-joint arm, torso, head and gripper initialized')
    finally:io.close();rclpy.shutdown()
