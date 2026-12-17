"""Central geometric route reservations with bounded waiting and peer exclusion."""
from contextlib import contextmanager
import copy
import threading
import time
import numpy as np
from scipy.spatial import cKDTree


def sample_route(route,step=.08):
    points=[]
    for a,b in zip(route,route[1:]):
        points.extend(np.linspace(a,b,max(2,int(np.linalg.norm(np.array(a)-b)/step)+1)))
    return np.array(points if points else route,dtype=float)


def routes_conflict(a,b,clearance=.95):
    return bool((cKDTree(sample_route(a)).query(sample_route(b))[0]<clearance).any())


def plan_with_margin_escape(planner,start,goal,physical_radius=.35):
    """Leave only an inflated margin; never plan out of a physical overlap.

    A completed dock turn can move the belief a few centimetres into the 8 cm
    padding. Check a short departure at body radius + 4 cm, then restore the
    normal padding for every subsequent segment. The navigator turns first,
    then drives forward with its normal laser guard (no blind reversing).
    """
    if planner.free(*start):return planner.plan(start,goal),None
    if not planner.free(*goal):raise RuntimeError('Navigation start or destination is occupied')
    departure=copy.copy(planner);departure.radius=physical_radius+.04
    if not departure.free(*start):raise RuntimeError('Navigation start or destination is occupied')
    candidates=[]
    for angle in np.linspace(0.,2*np.pi,24,endpoint=False):
        point=[start[0]+.24*np.cos(angle),start[1]+.24*np.sin(angle)]
        if not planner.free(*point) or not departure.line_free(start,point):continue
        try:tail=planner.plan(point,goal)
        except RuntimeError:continue
        length=sum(float(np.linalg.norm(np.array(a)-b)) for a,b in zip(tail,tail[1:]))
        candidates.append((length,point,tail))
    if not candidates:raise RuntimeError('Navigation start or destination is occupied')
    _,point,tail=min(candidates,key=lambda value:value[0])
    return [list(start),*tail],{'start':list(start),'departure':point,'departure_radius_m':departure.radius}


def plan_docking_route(planner,start,goal,cfg):
    # Turn away from the table, then approach the dock facing forward. Turning
    # in the final 5 cm of clearance caused base slip and inflation-boundary starts.
    packing=any(abs(goal[0]-(xy[0]-.98))<.02 and abs(goal[1]-xy[1])<.4
                for xy in cfg['packing'].values())
    rack=any(abs(goal[0]-(xy[0]-1.))<.1 and abs(goal[1]-xy[1])<.4
             for xy in cfg['shelves'].values())
    dock=(packing or rack) and abs(goal[2])<.1
    target=[goal[0]-.35,goal[1]] if dock else goal[:2]
    route,escape=plan_with_margin_escape(planner,start,target,cfg['robot_radius'])
    if dock:
        if not planner.line_free(target,goal[:2]):raise RuntimeError('No collision-free navigation path')
        route.append(list(goal[:2]))
    return route,escape


class Traffic:
    def __init__(self,event=lambda *a,**k:None):
        self.condition=threading.Condition();self.active={};self.queue=[]
        self.wait_s={};self.peak_routes=0;self.event=event;self.conflict_waits=0

    @contextmanager
    def reserve(self,robot,plan,timeout=360):
        start=time.monotonic();announced=False
        with self.condition:
            if robot in self.active or robot in self.queue:raise RuntimeError('Robot already has a pending route')
            self.queue.append(robot)
        try:
            while True:
                try:route=plan()
                except RuntimeError as exc:
                    if str(exc) not in ['Navigation start or destination is occupied','No collision-free navigation path']:raise
                    if not announced:
                        self.event('TRAFFIC_REPLAN_WAIT',robot=robot,error=str(exc));announced=True
                    if time.monotonic()-start>timeout:raise RuntimeError('No free route before traffic deadline') from exc
                    with self.condition:self.condition.wait(timeout=.25)
                    continue
                with self.condition:
                    conflicts=[other for other,path in self.active.items() if routes_conflict(route,path)]
                    # A waiter with no feasible route must not prevent another
                    # robot from moving out of its way. Every wait is bounded.
                    if not conflicts:
                        self.queue.remove(robot);self.active[robot]=route
                        self.peak_routes=max(self.peak_routes,len(self.active));break
                    if not announced:
                        self.event('TRAFFIC_WAIT',robot=robot,conflicts=conflicts)
                        self.conflict_waits+=1;announced=True
                    if time.monotonic()-start>timeout:raise RuntimeError('Traffic reservation timed out')
                    self.condition.wait(timeout=.25)
            delay=time.monotonic()-start;self.wait_s[robot]=self.wait_s.get(robot,0.)+delay
            self.event('ROUTE_RESERVED',robot=robot,wait_s=delay,path=route)
            yield route
        finally:
            with self.condition:
                self.active.pop(robot,None)
                if robot in self.queue:self.queue.remove(robot)
                self.condition.notify_all()


def navigation_config(cfg):
    return {**cfg,'tables':{**cfg['shelves'],**cfg['packing']},'position_tolerance':.025}


from course_tiago.navigation import Navigator,GridPlanner


class CooperativeNavigator(Navigator):
    def __init__(self,io,cfg,traffic,peers):
        super().__init__(io,navigation_config(cfg));self.cfg=cfg;self.traffic=traffic;self.peers=peers

    def go(self,goal,timeout=300):
        self.io.wait(lambda:self.io.map_pose is not None and self.io.map_pose.pose.covariance[0]<.01,60,'fleet localization')
        escape=None
        def plan():
            nonlocal escape
            planner=GridPlanner(navigation_config(self.cfg))
            for name,peer in self.peers.items():
                if name==self.io.robot or peer.map_pose is None:continue
                p=peer.map_pose.pose.pose.position
                planner.rectangles.append([p.x,p.y,1.,1.])
            route,escape=plan_docking_route(planner,self.pose()[:2],goal,self.cfg)
            return route
        started=time.monotonic();trace_start=len(self.trace);replans=0
        while time.monotonic()-started<timeout:
            remaining=timeout-(time.monotonic()-started)
            try:
                with self.traffic.reserve(self.io.robot,plan,timeout=remaining) as path:
                    if escape:self.traffic.event('NAV_MARGIN_ESCAPE',robot=self.io.robot,**escape)
                    original=self.planner.plan;self.planner.plan=lambda *_:path
                    self.io.navigation_active=True
                    try:result=super().go(goal,timeout-(time.monotonic()-started))
                    finally:
                        self.io.navigation_active=False;self.planner.plan=original
                trace=np.array(self.trace[trace_start:])
                result.update(duration_s=time.monotonic()-started,replans=replans,margin_escape=escape,
                  distance_m=float(np.linalg.norm(np.diff(trace[:,1:3],axis=0),axis=1).sum()) if len(trace)>1 else 0.)
                return result
            except RuntimeError as exc:
                if str(exc)!='Laser blocked the path for 3 seconds':raise
                self.io.stop();replans+=1
                self.traffic.event('NAV_REPLAN',robot=self.io.robot,reason=str(exc),attempt=replans)
                time.sleep(.5)
        raise RuntimeError('Cooperative navigation deadline exceeded; robot stopped')

    def front_distance(self):
        deadline=time.monotonic()+3.;announced=False
        while self.io.scan is None or time.monotonic()-self.io.scan_received>1.:
            self.io.stop()
            if not announced:
                self.traffic.event('LASER_WAIT',robot=self.io.robot);announced=True
            if time.monotonic()>deadline:raise RuntimeError('Laser unavailable for 3 seconds; navigation remains stopped')
            time.sleep(.05)
        reading=super().front_distance()
        x,y,_=self.pose()
        for robot,peer in self.peers.items():
            if robot==self.io.robot or peer.map_pose is None:continue
            p=peer.map_pose.pose.pose.position
            # A second stop guard supplements route reservations; no ground truth.
            distance=float(np.hypot(p.x-x,p.y-y))
            if distance<.9:reading=min(reading,max(0.,distance-.45))
        return reading
