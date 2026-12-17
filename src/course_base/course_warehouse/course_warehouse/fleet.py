"""Shared visual inventory, cost-based allocation, cooperative navigation and arm delivery."""
import argparse
from concurrent.futures import ThreadPoolExecutor,as_completed
import json
import math
from pathlib import Path
import threading
import time
import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String
from rclpy.node import Node
import yaml
from .evaluation import Evaluator
from .io import FleetIO
from .manipulation import WarehouseArm
from .recording import FleetRecorder
from .semantics import OrderParser
from .traffic import CooperativeNavigator,Traffic
from .vision import Detector


class Fleet:
    def __init__(self,cfg,output,weights,truth,robots):
        self.cfg=cfg;self.output=Path(output);self.output.mkdir(parents=True,exist_ok=False)
        self.started=time.monotonic();self.lock=threading.RLock()
        self.events=(self.output/'events.jsonl').open('w');self.states={r:'INITIALIZING' for r in robots}
        self.ios={r:FleetIO(r,'fleet_worker') for r in robots}
        self.status=next(iter(self.ios.values())).create_publisher(String,'/warehouse/status',10)
        self.report=Node.create_publisher(next(iter(self.ios.values())),String,'/report',10)
        self.map_pub=next(iter(self.ios.values())).create_publisher(String,'/warehouse/semantic_map',10)
        self.traffic=Traffic(self.event);self.detector=Detector(weights,cfg['item_dimensions'])
        self.evaluator=Evaluator(truth);self.inventory={};self.scan_failures=[];self.jobs=[]
        self.nav={r:CooperativeNavigator(io,cfg,self.traffic,self.ios) for r,io in self.ios.items()}
        self.arms={r:WarehouseArm(io,cfg,self.ios) for r,io in self.ios.items()}
        self.contact_metrics={};self.max_active_jobs=0;self.active_jobs=0
        self.packing_slots={zone:0 for zone in cfg['packing']}
        next(iter(self.ios.values())).create_subscription(String,'/warehouse_sim/contact_metrics',
            lambda m:setattr(self,'contact_metrics',json.loads(m.data)),10)
        self.recorder=FleetRecorder(self.ios,self.output,self.states)
        for io in self.ios.values():io.communication_event=self.event

    def event(self,state,robot=None,**data):
        with self.lock:
            event={'state':state,'robot':robot,'wall_elapsed_s':time.monotonic()-self.started,**data}
            self.events.write(json.dumps(event,ensure_ascii=False)+'\n');self.events.flush()
            if robot:self.states[robot]=state+(' '+str(data.get('item','')) if 'item' in data else '')
            self.status.publish(String(data=json.dumps(event,ensure_ascii=False)))
            if robot and self.ios[robot].map_pose is not None:
                p=self.ios[robot].map_pose.pose.pose.position
                self.report.publish(String(data=json.dumps({'stamp':next(iter(self.ios.values())).get_clock().now().nanoseconds/1e9,
                  'classes':[robot+':'+state],'scores':[1.],'robot_x':p.x,'robot_y':p.y,
                  'robot_yaw':self.nav[robot].pose()[2],'loop':1,'waypoint_index':0})))
            print(json.dumps(event,ensure_ascii=False),flush=True)
            if state in ['LIFT','RELEASE','JOB_DONE','JOB_FAILED']:
                self.recorder.snapshot(f'{robot}_{state.lower()}_{int(time.monotonic()*1000)}')

    def items(self):
        with self.lock:return [dict(item) for item in self.inventory.values()]

    def ready(self):
        for name,io in self.ios.items():
            io.wait(lambda:io.joints is not None and io.rgb is not None and io.depth is not None and io.map_pose is not None,
              120,'robot sensors and localization')
            io.wait(lambda:abs(dict(zip(io.joints.name,io.joints.position)).get('arm_1_joint',0)-.5)<.03,
              60,'home arm posture')
            self.event('READY',robot=name)

    def survey(self):
        pending=set(self.cfg['shelves'])
        def worker(robot):
            io=self.ios[robot]
            while True:
                with self.lock:
                    if not pending:return
                    p=io.map_pose.pose.pose.position
                    shelf=min(pending,key=lambda s:math.dist((p.x,p.y),
                      (self.cfg['shelves'][s][0]-1.,self.cfg['shelves'][s][1])))
                    pending.remove(shelf)
                x,y=self.cfg['shelves'][shelf]
                self.event('SURVEY_NAV',robot=robot,shelf=shelf)
                try:
                    nav=self.nav[robot].go([x-1.,y,0.])
                    self.arms[robot].head(0.,-.65)
                    self.event('SURVEY_OBSERVE',robot=robot,shelf=shelf)
                    observations=self.detector.stable(io,timeout=10)
                    if not observations:raise RuntimeError('No stable YOLO observation on '+shelf)
                    for item in observations:
                        px,py,pz=item['position']
                        if abs(px-x)>.55 or abs(py-y)>.45:continue
                        key=shelf+'_'+item['class']
                        item.update(id=key,shelf=shelf,source_robot=robot,state='available')
                        with self.lock:self.inventory[key]=item
                    self.event('SHARED_DISCOVERY',robot=robot,shelf=shelf,observations=observations,navigation=nav)
                    self.map_pub.publish(String(data=json.dumps({'items':self.items()})))
                    cv2.imwrite(str(self.output/(robot+'_'+shelf+'_rgb.jpg')),io.rgb)
                except Exception as exc:
                    with self.lock:self.scan_failures.append({'robot':robot,'shelf':shelf,'error':str(exc)})
                    self.event('SURVEY_FAILED',robot=robot,shelf=shelf,error=str(exc))
        with ThreadPoolExecutor(len(self.ios)) as pool:
            list(pool.map(worker,self.ios))
        (self.output/'semantic_map.json').write_text(json.dumps(self.items(),indent=2))

    def allocate(self,orders):
        available=set(self.ios);remaining=list(orders);assignments=[];reserved=set()
        while available and remaining:
            bids=[]
            for robot in available:
                p=self.ios[robot].map_pose.pose.pose.position
                for index,order in remaining:
                    if order.robot not in ['auto',robot]:continue
                    dx,dy=self.cfg['packing'][order.destination]
                    occupants=[]
                    for peer_name,peer in self.ios.items():
                        pp=peer.map_pose.pose.pose.position
                        if math.dist((pp.x,pp.y),(dx-.98,dy))<.8:occupants.append(peer_name)
                    if occupants and robot not in occupants:continue
                    for item in self.items():
                        if item['class']!=order.item or item['id'] in reserved or item['state']!='available':continue
                        target=item['position'];dest=self.cfg['packing'][order.destination]
                        cost=math.dist((p.x,p.y),target[:2])+.15*math.dist(target[:2],dest)
                        bids.append((cost,robot,index,order,item))
            if not bids:break
            cost,robot,index,order,item=min(bids,key=lambda b:b[0])
            assignments.append((index,robot,order,item,cost));reserved.add(item['id']);available.remove(robot)
            remaining=[pair for pair in remaining if pair[0]!=index]
        if not assignments:
            raise RuntimeError('Orders cannot be assigned from visual inventory: '+str([o.to_dict() for _,o in remaining]))
        return assignments,remaining

    def deliver(self,assignment):
        index,robot,order,item,cost=assignment;io=self.ios[robot];started=time.monotonic()
        row={'index':index,'robot':robot,'order':order.to_dict(),'inventory_id':item['id'],
          'allocation_cost':cost,'success':False,'grasp_model':'idealized_fixed_joint'}
        def event(state,**data):
            # Preserve grasp/lift progress even if a later carry plan fails.
            with self.lock:
                if state=='PAYLOAD_ATTACHED':
                    row['grasped_model']=data['grasped_model']
                    self.inventory[item['id']]['state']='held'
                if 'lift_m' in data:row['lift_m']=data['lift_m']
                if state=='PAYLOAD_RELEASED':
                    self.inventory[item['id']].update(state='released',position=data['position'])
            self.event(state,robot=robot,item=order.item,**data)
        with self.lock:
            self.inventory[item['id']]['state']='reserved';self.active_jobs+=1
            self.max_active_jobs=max(self.max_active_jobs,self.active_jobs)
        try:
            shelf=self.cfg['shelves'][item['shelf']];target=item['position']
            event('NAV_TO_PICK',source_shelf=item['shelf'])
            row['pickup_navigation']=self.nav[robot].go([min(target[0]-.66,shelf[0]-.96),target[1],0.])
            self.arms[robot].head(0.,-.65)
            observations=self.detector.stable(io,order.item)
            item['position']=min(observations,key=lambda v:math.dist(v['position'],target))['position']
            event('TARGET_REOBSERVED',position=item['position'])
            row.update(self.arms[robot].pick(item,self.items(),event,self.evaluator))
            with self.lock:self.inventory[item['id']]['state']='held'
            x,y=self.cfg['packing'][order.destination]
            with self.lock:
                slot=self.packing_slots[order.destination]
                if slot>=3:raise RuntimeError('Packing zone has no free placement slot')
                self.packing_slots[order.destination]+=1
            y+=[0.,-.19,.19][slot]
            goal=[x-.29,y,.74+self.cfg['item_dimensions'][order.item][2]/2]
            event('NAV_TO_PACK',destination=order.destination)
            row['delivery_navigation']=self.nav[robot].go([x-.98,y,0.])
            self.arms[robot].place(item,goal,self.items(),event)
            row.update(self.evaluator.placement(io,row['grasped_model'],order.item,goal,row['lift_m']))
            if not row['success']:raise RuntimeError('Independent object/placement score failed')
            with self.lock:self.inventory[item['id']].update(state='delivered',position=goal)
            event('JOB_DONE',placement_error_m=row['placement_error_m'])
        except Exception as exc:
            with self.lock:
                self.inventory[item['id']]['state']=('failed_held' if
                  self.arms[robot].grasp_state!='released' else 'failed')
            row['error']=str(exc);event('JOB_FAILED',error=str(exc))
        finally:
            io.stop();row['duration_s']=time.monotonic()-started
            with self.lock:self.jobs.append(row);self.active_jobs-=1
            (self.output/(f'job_{index}_{robot}.json')).write_text(json.dumps(row,ensure_ascii=False,indent=2))
        return row

    def run(self,instruction,parser):
        self.ready();self.event('PARSE_COMMAND',instruction=instruction)
        start=time.monotonic();orders,detail=parser.parse(instruction)
        self.event('ORDERS_ACCEPTED',orders=[o.to_dict() for o in orders],llm=detail,parse_s=time.monotonic()-start)
        self.survey();pending=list(enumerate(orders));rows=[]
        while pending:
            assignments,pending=self.allocate(pending)
            self.event('ALLOCATION',assignments=[{'robot':a[1],'order':a[2].to_dict(),'item':a[3]['id'],'cost':a[4]} for a in assignments])
            with ThreadPoolExecutor(len(self.ios)) as pool:
                rows.extend(pool.map(self.deliver,assignments))
        return {'success':all(r['success'] for r in rows),'instruction':instruction,'jobs':rows}

    def close(self,result):
        for io in self.ios.values():io.stop()
        result.setdefault('jobs',self.jobs)
        result.update(duration_s=time.monotonic()-self.started,inventory=self.items(),survey_failures=self.scan_failures,
          traffic={'wait_s':self.traffic.wait_s,'conflict_waits':self.traffic.conflict_waits,'peak_simultaneous_routes':self.traffic.peak_routes},
          peak_active_jobs=self.max_active_jobs,contact_metrics=self.contact_metrics,
          communication={name:{'recoveries':io.link_incidents,'unrecovered':io.link_gap} for name,io in self.ios.items()},
          perception={'backend':'trained_yolov8n_rgbd','calls':self.detector.calls,
            'mean_inference_s':float(np.mean(self.detector.latencies)) if self.detector.latencies else None})
        for name,nav in self.nav.items():(self.output/(name+'_trajectory.json')).write_text(json.dumps(nav.trace))
        time.sleep(1.);self.recorder.close();result['video_error']=self.recorder.error
        (self.output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));self.events.close()
        for io in self.ios.values():io.close()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--instruction',default='把水瓶送到A区，罐子送到B区，纸盒送到C区')
    parser.add_argument('--robots',type=int,default=3)
    parser.add_argument('--backend',choices=['qwen','rules'],default='qwen')
    parser.add_argument('--model',default=str(Path.home()/'tiago_course_ws/models/qwen2.5-0.5b'))
    parser.add_argument('--weights',default=str(Path.home()/'tiago_course_ws/warehouse/training/warehouse_v1/weights/best.pt'))
    parser.add_argument('--truth',default=str(Path.home()/'tiago_course_ws/warehouse/run/stock_truth.json'))
    parser.add_argument('--output',default=str(Path.home()/'tiago_course_ws/warehouse/results'/time.strftime('%Y%m%d_%H%M%S')))
    args,ros=parser.parse_known_args();rclpy.init(args=ros)
    cfg=yaml.safe_load((Path(get_package_share_directory('course_warehouse'))/'config/warehouse.yaml').read_text())
    fleet=None;result={'success':False}
    try:
        language=OrderParser(args.model,args.backend)
        fleet=Fleet(cfg,args.output,args.weights,args.truth,list(cfg['robots'])[:args.robots])
        result=fleet.run(args.instruction,language)
    except (Exception,KeyboardInterrupt) as exc:
        result['error']=str(exc)
        if fleet:fleet.event('FLEET_FAILED',error=str(exc))
        else:raise
    finally:
        if fleet:fleet.close(result)
        rclpy.shutdown()
    print(json.dumps(result,ensure_ascii=False,indent=2))
    if not result['success']:raise SystemExit(1)
