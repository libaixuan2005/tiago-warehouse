"""Collision-aware MoveIt planning and real Gazebo gripper contact."""
import math
import time

import PyKDL as kdl
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                            OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPlanningScene
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint


def pose_of(value):
    result = Pose()
    result.position.x, result.position.y, result.position.z = value.p
    q = value.M.GetQuaternion()
    result.orientation.x, result.orientation.y, result.orientation.z, result.orientation.w = q
    return result


def box(object_id, xyz, dimensions, reference='course_map'):
    result = CollisionObject()
    result.header.frame_id = reference
    result.id = object_id
    primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(dimensions))
    result.primitives = [primitive]
    result.primitive_poses = [pose_of(kdl.Frame(kdl.Vector(*xyz)))]
    result.operation = CollisionObject.ADD
    return result


class Manipulator:
    def __init__(self, io):
        self.io = io

    def apply(self, objects=(), attached=(), allowed=None):
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = list(objects)
        request.scene.robot_state.attached_collision_objects = list(attached)
        if allowed is not None:
            request.scene.allowed_collision_matrix = allowed
        if not self.io.call(ApplyPlanningScene, '/apply_planning_scene', request).success:
            raise RuntimeError('MoveIt rejected planning-scene update')

    def trajectory(self, controller, names, positions, seconds=2.0, contact=False):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(names)
        point = JointTrajectoryPoint(positions=list(positions))
        point.time_from_start.sec = int(seconds)
        point.time_from_start.nanosec = int((seconds % 1) * 1e9)
        goal.trajectory.points = [point]
        goal.goal_time_tolerance.sec = 3
        result = self.io.action(FollowJointTrajectory, f'/{controller}/follow_joint_trajectory', goal, seconds + 15)
        if result.error_code != 0 and not contact:
            raise RuntimeError(f'{controller}: {result.error_code}: {result.error_string}')
        return result

    def gripper(self, opening):
        return self.trajectory('gripper_controller',
                               ['gripper_left_finger_joint', 'gripper_right_finger_joint'],
                               [opening / 2, opening / 2], 2.0, contact=opening < .05)

    def head(self, pan=0., tilt=-.65):
        return self.trajectory('head_controller', ['head_1_joint', 'head_2_joint'], [pan, tilt], 2.)

    def target(self, xyz, yaw=math.pi/2):
        # gripper_link local -Z is the finger direction. Rz(yaw) points fingers down.
        return kdl.Frame(kdl.Rotation.RPY(0, 0, yaw), kdl.Vector(*xyz))

    def move(self, target, plan_only=False):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = 'arm_torso'
        req.pipeline_id = 'ompl'
        req.planner_id = 'RRTConnectkConfigDefault'
        req.num_planning_attempts = 5
        req.allowed_planning_time = 8.
        req.max_velocity_scaling_factor = .25
        req.max_acceleration_scaling_factor = .25
        req.start_state.is_diff = True
        constraints = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = 'course_map'
        pc.link_name = 'gripper_link'
        pc.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[.004])]
        pc.constraint_region.primitive_poses = [pose_of(target)]
        pc.weight = 1.
        oc = OrientationConstraint()
        oc.header.frame_id = 'course_map'
        oc.link_name = 'gripper_link'
        oc.orientation = pose_of(target).orientation
        oc.absolute_x_axis_tolerance = .04
        oc.absolute_y_axis_tolerance = .04
        oc.absolute_z_axis_tolerance = .04
        oc.weight = 1.
        constraints.position_constraints = [pc]
        constraints.orientation_constraints = [oc]
        req.goal_constraints = [constraints]
        goal.planning_options.plan_only = plan_only
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2
        result = self.io.action(MoveGroup, '/move_action', goal)
        if result.error_code.val != 1:
            raise RuntimeError(f'MoveIt pose planning/execution failed: {result.error_code.val}')
        return result

    def cartesian(self, target):
        request = GetCartesianPath.Request()
        request.header.frame_id = 'course_map'
        request.group_name = 'arm_torso'
        request.link_name = 'gripper_link'
        request.start_state.joint_state = self.io.joints
        request.start_state.is_diff = True
        request.waypoints = [pose_of(target)]
        request.max_step = .008
        request.jump_threshold = 0.
        request.revolute_jump_threshold = .35
        request.prismatic_jump_threshold = .03
        request.avoid_collisions = True
        result = self.io.call(GetCartesianPath, '/compute_cartesian_path', request)
        if result.error_code.val != 1 or result.fraction < .98:
            raise RuntimeError(f'Cartesian path incomplete: {result.fraction:.3f}, code {result.error_code.val}')
        # Service timing can be too aggressive. Slow down the trajectory consistently.
        for point in result.solution.joint_trajectory.points:
            duration = (point.time_from_start.sec + point.time_from_start.nanosec / 1e9) * 2.5
            point.time_from_start.sec = int(duration)
            point.time_from_start.nanosec = int((duration % 1) * 1e9)
            point.velocities = [x / 2.5 for x in point.velocities]
            point.accelerations = [x / 6.25 for x in point.accelerations]
        goal = ExecuteTrajectory.Goal(trajectory=result.solution)
        execution = self.io.action(ExecuteTrajectory, '/execute_trajectory', goal)
        if execution.error_code.val != 1:
            raise RuntimeError(f'Cartesian execution failed: {execution.error_code.val}')

    def attach_for_planning(self, object_id, xyz, dimensions):
        # This only models the payload in MoveIt. Gazebo must lift it through contact.
        gripper_from_odom = self.io.transform('course_map', 'gripper_link').Inverse()
        obj = box(object_id, (0., 0., 0.), dimensions, 'gripper_link')
        obj.primitive_poses = [pose_of(gripper_from_odom * kdl.Frame(kdl.Vector(*xyz)))]
        attached = AttachedCollisionObject()
        attached.link_name = 'gripper_link'
        attached.touch_links = ['gripper_link', 'gripper_left_finger_link', 'gripper_right_finger_link']
        attached.object = obj
        # MoveIt removes the matching world object when attaching it. An extra
        # REMOVE in the same diff can fail after that removal on Humble.
        self.apply(attached=[attached])

    def detach_for_planning(self, object_id):
        attached = AttachedCollisionObject(link_name='gripper_link')
        attached.object.id = object_id
        attached.object.operation = CollisionObject.REMOVE
        self.apply(attached=[attached])
