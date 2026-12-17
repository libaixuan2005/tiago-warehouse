#!/usr/bin/env python3
"""Lab15: camera outage degradation, stale-data rejection, pose-reset recovery.

Localization recovery preserves the last trusted map->odom alignment and
composes it with current odometry. It does NOT use Gazebo ground-truth poses.
This handles corrupted initial-pose inputs, not physical robot kidnapping.
"""
import json
import math
import time
import py_trees as pt
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_ros import TransformException
from course_ugv.bt_energy import EnergyBT
from course_ugv.bt_park import Leaf, Status, run_node


def angle_delta(a,b):
    return math.atan2(math.sin(a-b),math.cos(a-b))


def compose_pose(alignment, odometry):
    x,y,yaw=alignment[:3]
    ox,oy,oyaw=odometry[:3]
    return [x+math.cos(yaw)*ox-math.sin(yaw)*oy,
            y+math.sin(yaw)*ox+math.cos(yaw)*oy,angle_delta(yaw+oyaw,0.)]


class LocalizationHold(Leaf):
    def update(self):
        return Status.SUCCESS if self.bb.localization_hold else Status.FAILURE


class StopAndResetPose(Leaf):
    def initialise(self):
        self.node.navigation.cancel()
        self.deadline=time.monotonic()+self.node.config['localization_timeout']

    def update(self):
        n=self.node
        if time.monotonic()>self.deadline:raise RuntimeError('No terminal action/fresh odometry for localization reset')
        if n.navigation.task is not None:
            if n.navigation.poll()=='running':return Status.RUNNING
            n.system_event('localization_action_terminal',result=n.navigation.consume())
        odometry=n.transform_pose('odom',n.config['robot_frame'])
        if odometry is None:return Status.RUNNING
        recovered=compose_pose(n.trusted_alignment,odometry)
        n.setInitialPose(n._make_goal(*recovered))
        n.reset_wall=time.monotonic()
        n.system_event('localization_reset_sent',pose=recovered,
                       trusted_map_to_odom=list(n.trusted_alignment[:3]),
                       source='last_trusted_alignment_plus_current_odometry')
        return Status.SUCCESS


class WaitForLocalization(Leaf):
    def initialise(self):self.stable=0;self.deadline=time.monotonic()+self.node.config['localization_timeout']

    def update(self):
        n=self.node
        alignment=n.transform_pose('map','odom')
        if alignment is not None and n.initial_pose_received:
            distance=math.hypot(alignment[0]-n.trusted_alignment[0],alignment[1]-n.trusted_alignment[1])
            yaw=abs(angle_delta(alignment[2],n.trusted_alignment[2]))
            self.stable=self.stable+1 if distance<=n.config['recovery_translation'] and yaw<=n.config['recovery_yaw'] else 0
            if self.stable>=n.config['localization_stable_ticks']:
                checkpoint=self.bb.localization_checkpoint
                if self.bb.waypoint_index!=checkpoint['waypoint_index'] or self.bb.patrol_done!=checkpoint['patrol_done']:
                    raise RuntimeError('Localization recovery changed mission checkpoint')
                self.bb.localization_hold=False
                self.bb.localization_recoveries+=1
                n.trusted_alignment=alignment
                n.pending=None
                self.bb.targets=None;self.bb.anomaly_active=False
                n.state='RETURN_HOME' if self.bb.patrol_done else 'PATROL'
                n.system_event('localization_recovered',alignment_error_m=distance,yaw_error_rad=yaw,
                               checkpoint=checkpoint)
                return Status.SUCCESS
        if time.monotonic()>self.deadline:
            raise RuntimeError('Localization failed to recover; motion remains canceled')
        return Status.RUNNING


class RobustBT(EnergyBT):
    blackboard_keys=EnergyBT.blackboard_keys+['localization_hold','localization_checkpoint','localization_recoveries']

    def __init__(self):
        super().__init__('bt_robust')
        defaults=dict(perception_timeout=2.,jump_translation=.75,jump_yaw=.8,
                      recovery_translation=.35,recovery_yaw=.35,localization_timeout=12.,
                      localization_stable_ticks=3)
        for name,value in defaults.items():
            self.declare_parameter(name,value,ParameterDescriptor(read_only=True))
            self.config[name]=self.get_parameter(name).value
            if not math.isfinite(self.config[name]) or self.config[name]<=0:raise ValueError(name+' must be positive')
        self.bb.localization_hold=False;self.bb.localization_checkpoint=None;self.bb.localization_recoveries=0
        self.trusted_alignment=None;self.last_fresh_detection=None
        self.health_started=time.monotonic()
        self.perception_degraded=False;self.stale_detections=0;self.last_stale_event=-math.inf
        self.system_pub=self.create_publisher(String,'/system_health',QoSProfile(depth=20,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.system_log=(self.artifacts/'system_health.jsonl').open('w') if self.artifacts else None
        branches=list(self.root.children);self.root.remove_all_children()
        self.root=pt.composites.Selector('RobustRoot',memory=False,children=[
            pt.composites.Sequence('LocalizationRecovery',memory=True,children=[
                LocalizationHold('LocalizationHold',self),StopAndResetPose('StopAndResetPose',self),
                WaitForLocalization('WaitForLocalization',self)]),*branches])
        self.tree=pt.trees.BehaviourTree(self.root);self.tree.visitors.append(self.visitor);self.tree.setup()

    def _on_detect(self,message):
        age=self.get_clock().now().nanoseconds/1e9-message.header.stamp.sec-message.header.stamp.nanosec/1e9
        if not -.2<=age<=self.config['detection_max_age']:
            self.stale_detections+=1
            if time.monotonic()-self.last_stale_event>1.:
                self.last_stale_event=time.monotonic()
                self.system_event('stale_detection_rejected',age_s=age,rejected_total=self.stale_detections)
            return
        self.last_fresh_detection=time.monotonic()
        super()._on_detect(message)

    def transform_pose(self,parent,child):
        try:t=self.tf_buffer.lookup_transform(parent,child,rclpy.time.Time())
        except TransformException:return None
        stamp=t.header.stamp.sec+t.header.stamp.nanosec/1e9
        if abs(self.get_clock().now().nanoseconds/1e9-stamp)>2.:return None
        p,q=t.transform.translation,t.transform.rotation
        pose=(p.x,p.y,2*math.atan2(q.z,q.w),stamp)
        return pose if all(math.isfinite(v) for v in pose) else None

    def prepare_mission(self):
        self.health_started=time.monotonic()
        super().prepare_mission()
        self.health_started=time.monotonic()

    def before_tick(self):
        super().before_tick()
        now=time.monotonic()
        missing=now-(self.last_fresh_detection if self.last_fresh_detection is not None else self.health_started)>self.config['perception_timeout']
        if missing!=self.perception_degraded:
            self.perception_degraded=missing
            if missing:self.pending=None
            self.system_event('perception_degraded' if missing else 'perception_recovered',
                               policy='continue_navigation_without_visual_reaction' if missing else 'react_to_fresh_detections')
        alignment=self.transform_pose('map','odom')
        if alignment is None or self.bb.localization_hold:return
        if self.trusted_alignment is not None:
            distance=math.hypot(alignment[0]-self.trusted_alignment[0],alignment[1]-self.trusted_alignment[1])
            yaw=abs(angle_delta(alignment[2],self.trusted_alignment[2]))
            if distance>self.config['jump_translation'] or yaw>self.config['jump_yaw']:
                self.bb.localization_hold=True
                self.bb.localization_checkpoint=dict(waypoint_index=self.bb.waypoint_index,patrol_done=self.bb.patrol_done)
                self.pending=None;self.state='LOCALIZATION_HOLD'
                self.system_event('localization_jump_detected',translation_jump_m=distance,yaw_jump_rad=yaw,
                                   checkpoint=self.bb.localization_checkpoint)
                return
        self.trusted_alignment=alignment

    def system_event(self,event,**extra):
        payload=dict(event=event,stamp=self.get_clock().now().nanoseconds/1e9,wall_stamp=time.time(),
                     state=self.state,waypoint_index=self.bb.waypoint_index,
                     perception_degraded=self.perception_degraded,stale_detections=self.stale_detections,**extra)
        encoded=json.dumps(payload,ensure_ascii=False,allow_nan=False)
        self.system_pub.publish(String(data=encoded))
        self.get_logger().info('[HEALTH] '+encoded)
        if self.system_log:self.system_log.write(encoded+'\n');self.system_log.flush()

    def destroy_node(self):
        if getattr(self,'system_log',None):self.system_log.close()
        super().destroy_node()


def main(args=None):run_node(RobustBT,args)


if __name__=='__main__':main()
