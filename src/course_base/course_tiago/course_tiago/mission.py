"""Explicit task state machine for visual picking, transport and placement."""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .evaluation import entity_pose, placement_score, navigation_score
from .manipulation import Manipulator, box
from .navigation import Navigator
from .recording import Recorder
from .ros_io import RobotIO
from .semantics import QwenParser, parse_rules


class Mission:
    def __init__(self,io,cfg,output,record=True):
        self.io=io;self.cfg=cfg;self.arm=Manipulator(io);self.nav=Navigator(io,cfg)
        self.output=Path(output);self.output.mkdir(parents=True,exist_ok=True)
        self.events=(self.output/'events.jsonl').open('a',encoding='utf-8')
        self.state='INITIALIZING';self.items=[];self.detection_received=0.;self.grasp_state='released'
        self.observed={};self.task=None;self.started=time.monotonic()
        self.report=io.create_publisher(String,'/report',10)
        self.status=io.create_publisher(String,'/course/task_status',10)
        self.subscription=io.create_subscription(String,'/course/detections',self.on_detections,10)
        self.grasp_subscription=io.create_subscription(String,'/course_sim/grasp_state',
            lambda m:setattr(self,'grasp_state',m.data),10)
        self.recorder=Recorder(io,output,cfg) if record else None
        self.result={'success':False,'grasp_mode':'idealized_fixed_joint','perception':'hsv_rgbd'}

    def on_detections(self,message):
        try:self.items=json.loads(message.data)['detections'];self.detection_received=time.monotonic()
        except (ValueError,KeyError,TypeError):pass

    def event(self,state,**data):
        self.state=state
        event={'state':state,'wall_elapsed_s':time.monotonic()-self.started,
               'sim_stamp':self.io.get_clock().now().nanoseconds/1e9,**data}
        self.events.write(json.dumps(event,ensure_ascii=False)+'\n');self.events.flush()
        self.io.get_logger().info(json.dumps(event,ensure_ascii=False))
        self.status.publish(String(data=json.dumps(event,ensure_ascii=False)))
        if self.recorder:self.recorder.state=state;self.recorder.snapshot(state.lower())
        if self.io.map_pose is not None:
            x,y,yaw=self.nav.pose()
            self.report.publish(String(data=json.dumps({'stamp':event['sim_stamp'],
                'classes':[state],'scores':[1.],'robot_x':x,'robot_y':y,'robot_yaw':yaw,
                'loop':1,'waypoint_index':0})))

    def prepare_scene(self,attached_color=None):
        objects=[];dx,dy,dz=self.cfg['table_size'];h=self.cfg['table_height']
        for name,(x,y) in self.cfg['tables'].items():
            objects.append(box(name+'_table',(x,y,h-dz/2),(dx,dy,dz)))
            for i,(sx,sy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):
                objects.append(box(f'{name}_leg_{i}',(x+sx*(dx/2-.04),y+sy*(dy/2-.04),(h-dz)/2),(.04,.04,h-dz)))
        for i,(x,y,dx,dy) in enumerate(self.cfg['obstacles']):
            objects.append(box(f'obstacle_{i}',(x,y,.35),(dx,dy,.7)))
        for color,position in self.observed.items():
            if color!=attached_color:objects.append(box(color+'_block',position,self.cfg['block_size']))
        self.arm.apply(objects)

    def observe(self,color):
        samples=[];last_stamp=None;end=time.monotonic()+15
        while time.monotonic()<end:
            if time.monotonic()-self.detection_received<.6:
                for item in self.items:
                    self.observed[item['color']]=item['position']
                    if item['color']==color and item['image_stamp']!=last_stamp:
                        samples.append(item['position']);last_stamp=item['image_stamp']
                if len(samples)>=5:
                    values=np.array(samples[-5:])
                    if np.max(np.std(values,axis=0))<.015:
                        position=np.median(values,axis=0).tolist()
                        self.observed[color]=position
                        return position
            time.sleep(.08)
        raise RuntimeError(f'No stable RGB-D detection for {color}; target coordinates were not guessed')

    def run(self,instruction,backend,model_path):
        self.event('WAIT_ROBOT')
        self.io.wait(lambda:self.io.joints is not None and self.io.rgb is not None and self.io.odom is not None,90)
        # Official bringup runs the home motion; wait for it to finish before taking control.
        self.io.wait(lambda:abs(dict(zip(self.io.joints.name,self.io.joints.position)).get('arm_1_joint',0)-.5)<.05,
                     60,'TIAGo home motion')
        time.sleep(1)
        self.event('PARSE_INSTRUCTION',instruction=instruction,backend=backend)
        begin=time.monotonic()
        parser=QwenParser(model_path) if backend=='qwen' else None
        self.task=parser.parse(instruction) if parser else parse_rules(instruction)
        self.result.update(task=self.task.to_dict(),instruction=instruction,semantic_backend=backend,
                           semantic_latency_s=time.monotonic()-begin)
        if self.recorder:self.recorder.task=f'{self.task.color} block -> zone {self.task.destination}'
        self.event('NAVIGATE_PICKUP')
        self.result['pickup_navigation']=self.nav.go(self.cfg['stations']['pickup'])
        self.arm.head(0.,-.65);self.arm.gripper(.085);time.sleep(1)
        self.event('OBSERVE')
        target=self.observe(self.task.color)
        self.prepare_scene()
        actual=entity_pose(self.io,self.task.color+'_block')
        initial_z=actual[2]
        self.result['perception_error_m']=float(np.linalg.norm(np.array(target)-actual))
        self.result['visual_target']=target
        self.event('PREGRASP',position=target)
        self.arm.move(self.arm.target((target[0],target[1],target[2]+.35)))
        self.event('APPROACH')
        self.arm.cartesian(self.arm.target((target[0],target[1],target[2]+.20)))
        self.event('CLOSE_GRIPPER')
        response=self.io.call(SetBool,'/course_sim/grasp_'+self.task.color+'_block',SetBool.Request(data=True))
        if not response.success:raise RuntimeError(response.message)
        # A position-controlled simulated finger must not be driven through the
        # whole block. A small preload provides contact without ejecting it.
        self.arm.gripper(self.cfg['block_size'][1]-.002)
        self.io.wait(lambda:self.grasp_state==self.task.color+'_block',3,'conditional grasp latch')
        self.arm.attach_for_planning(self.task.color+'_block',target,self.cfg['block_size'])
        self.event('LIFT')
        self.arm.cartesian(self.arm.target((target[0],target[1],target[2]+.32)))
        time.sleep(2)
        lift=entity_pose(self.io,self.task.color+'_block')[2]-initial_z
        self.result['lift_m']=lift
        if lift<.05:raise RuntimeError(f'Physical grasp failed: measured lift {lift:.3f} m')
        self.event('CARRY',lift_m=lift)
        x,y,_=self.nav.pose()
        self.arm.move(self.arm.target((x+.30,y+.10,1.18)))
        self.event('NAVIGATE_DELIVERY')
        self.result['delivery_navigation']=self.nav.go(self.cfg['stations']['delivery'])
        self.result['delivery_navigation'].update(navigation_score(self.io,self.cfg['stations']['delivery']))
        self.prepare_scene(attached_color=self.task.color)
        goal=self.cfg['destinations'][self.task.destination]
        self.event('PREPLACE')
        self.arm.move(self.arm.target((goal[0],goal[1],goal[2]+.35)))
        self.event('LOWER')
        self.arm.cartesian(self.arm.target((goal[0],goal[1],goal[2]+.20)))
        self.event('RELEASE')
        self.arm.gripper(.09)
        self.io.call(SetBool,'/course_sim/grasp_'+self.task.color+'_block',SetBool.Request(data=False))
        self.arm.detach_for_planning(self.task.color+'_block')
        time.sleep(1)
        self.arm.cartesian(self.arm.target((goal[0],goal[1],goal[2]+.32)))
        time.sleep(1)
        self.event('VERIFY')
        self.result.update(placement_score(entity_pose(self.io,self.task.color+'_block'),goal,lift))
        if not self.result['success']:raise RuntimeError('Measured placement failed the acceptance thresholds')
        self.event('DONE',placement_error_m=self.result['placement_error_m'])
        return self.result

    def finish(self):
        self.io.stop()
        self.result['duration_s']=time.monotonic()-self.started
        self.result['last_state']=self.state
        (self.output/'trajectory.json').write_text(json.dumps(self.nav.trace))
        if self.recorder:
            try:
                time.sleep(2);self.recorder.close()
                self.result['video_error']=self.recorder.error
            except Exception as exc:self.result['video_error']=str(exc)
        (self.output/'result.json').write_text(json.dumps(self.result,ensure_ascii=False,indent=2))
        self.events.close()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--instruction',default='把红色方块送到A区')
    parser.add_argument('--backend',choices=['rules','qwen'],default='rules')
    parser.add_argument('--model',default=str(Path.home()/'tiago_course_ws/models/qwen2.5-0.5b'))
    parser.add_argument('--output',default=str(Path.home()/'tiago_course_ws/results'/time.strftime('%Y%m%d-%H%M%S')))
    parser.add_argument('--no-record',action='store_true')
    args,ros_args=parser.parse_known_args()
    rclpy.init(args=ros_args)
    io=RobotIO()
    cfg=yaml.safe_load((Path(get_package_share_directory('course_tiago'))/'config/scene.yaml').read_text())
    mission=Mission(io,cfg,args.output,not args.no_record)
    success=False
    try:
        mission.run(args.instruction,args.backend,args.model);success=True
    except (Exception,KeyboardInterrupt) as exc:
        mission.result['error']=str(exc)
        mission.event('FAILED',reason=str(exc))
    finally:
        try:mission.finish()
        finally:io.close();rclpy.shutdown()
    if not success:raise SystemExit(1)
