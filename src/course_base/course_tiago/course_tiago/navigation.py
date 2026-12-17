"""Inflated-grid A* and odometry feedback with a laser emergency stop."""
import heapq
import math
import time

import numpy as np
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class GridPlanner:
    def __init__(self, cfg):
        self.bounds = cfg['bounds']
        self.resolution = cfg['grid_resolution']
        self.radius = cfg['robot_radius']+.08
        self.rectangles = [list(v) for v in cfg['obstacles']]
        self.rectangles += [[*xy, *cfg['table_size'][:2]] for xy in cfg['tables'].values()]
        self.dynamic = []

    def free(self, x, y):
        x0,x1,y0,y1 = self.bounds
        r = self.radius
        if not x0+r <= x <= x1-r or not y0+r <= y <= y1-r:
            return False
        for ox,oy,dx,dy in self.rectangles:
            if abs(x-ox) <= dx/2+r and abs(y-oy) <= dy/2+r:
                return False
        return all(math.hypot(x-ox, y-oy) > r for ox,oy in self.dynamic)

    def line_free(self, a, b):
        steps = max(2, int(math.dist(a,b)/(self.resolution*.4))+1)
        return all(self.free(a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t)
                   for t in np.linspace(0,1,steps))

    def plan(self, start, goal):
        res = self.resolution
        origin = (self.bounds[0], self.bounds[2])
        cell = lambda p: (round((p[0]-origin[0])/res), round((p[1]-origin[1])/res))
        point = lambda c: (origin[0]+c[0]*res, origin[1]+c[1]*res)
        begin, end = cell(start), cell(goal)
        if not self.free(*start) or not self.free(*goal):
            raise RuntimeError('Navigation start or destination is occupied')
        queue = [(math.dist(begin,end),0.,begin)]
        cost = {begin:0.}; previous = {}
        while queue:
            _,g,current = heapq.heappop(queue)
            if g > cost[current]+1e-8:
                continue
            if current == end:
                path = [current]
                while path[-1] != begin:
                    path.append(previous[path[-1]])
                raw = [tuple(start), *[point(c) for c in reversed(path)], tuple(goal)]
                smooth = [raw[0]]; index=0
                while index < len(raw)-1:
                    target = len(raw)-1
                    while target > index+1 and not self.line_free(raw[index],raw[target]):
                        target -= 1
                    smooth.append(raw[target]); index=target
                return smooth
            for dx,dy in [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]:
                nxt=(current[0]+dx,current[1]+dy)
                if not self.line_free(point(current),point(nxt)):
                    continue
                ng=g+math.hypot(dx,dy)
                if ng < cost.get(nxt,float('inf')):
                    cost[nxt]=ng;previous[nxt]=current
                    heapq.heappush(queue,(ng+math.dist(nxt,end),ng,nxt))
        raise RuntimeError('No collision-free navigation path')


class Navigator:
    def __init__(self, io, cfg):
        self.io=io
        self.planner=GridPlanner(cfg)
        self.position_tolerance=cfg.get('position_tolerance',.06)
        self.publisher=io.create_publisher(Path,'/course/navigation_path',10)
        self.trace=[]

    def pose(self):
        p=self.io.map_pose.pose.pose
        q=p.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        return p.position.x,p.position.y,yaw

    def front_distance(self):
        scan=self.io.scan
        if scan is None or time.monotonic()-self.io.scan_received > 1.:
            raise RuntimeError('Laser data missing/stale; stopping navigation')
        angles=scan.angle_min+np.arange(len(scan.ranges))*scan.angle_increment
        ranges=np.array(scan.ranges)
        valid=np.isfinite(ranges)&(ranges>scan.range_min)&(ranges<scan.range_max)
        points=np.stack((ranges[valid]*np.cos(angles[valid]),ranges[valid]*np.sin(angles[valid]),
                         np.zeros(int(valid.sum()))),axis=1)
        transform=self.io.transform('base_footprint',scan.header.frame_id)
        rotation=np.array([[transform.M[i,j] for j in range(3)] for i in range(3)])
        points=points@rotation.T+np.array(list(transform.p))
        # Account for the laser's 0.202 m forward offset. Reject returns inside
        # the robot's own footprint; check the swept corridor in base coordinates.
        distances=np.linalg.norm(points[:,:2],axis=1)
        # scan_raw includes reflections from the forward charging dock, whose
        # URDF origin is x=0.2675 m. Crop the known body envelope in base frame.
        self_body=(points[:,0]>-.33)&(points[:,0]<.38)&(np.abs(points[:,1])<.31)
        front=(points[:,0]>0)&(np.abs(points[:,1])<.30)&~self_body
        return float(distances[front].min()) if front.any() else float('inf')

    def go(self, goal, timeout=120):
        self.io.wait(lambda:self.io.map_pose is not None and self.io.scan is not None and
                     self.io.map_pose.pose.covariance[0]<.01,20,'laser-corrected localization')
        x,y,_=self.pose();path=self.planner.plan((x,y),goal[:2])
        message=Path();message.header.frame_id='course_map'
        for x,y in path:
            p=PoseStamped();p.header=message.header;p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.w=1.
            message.poses.append(p)
        self.publisher.publish(message)
        start=time.monotonic();index=1;distance=0.;last=self.pose();minimum=float('inf');blocked=None;uncertain=None
        position_reached=False
        try:
            while time.monotonic()-start<timeout:
                if time.monotonic()-self.io.map_received>1. or self.io.map_pose.pose.covariance[0]>.01:
                    self.io.stop();uncertain=uncertain or time.monotonic()
                    if time.monotonic()-uncertain>3.:
                        raise RuntimeError('Localization stale/uncertain for 3 seconds; stopping navigation')
                    time.sleep(.05);continue
                uncertain=None
                x,y,yaw=self.pose();distance+=math.hypot(x-last[0],y-last[1]);last=(x,y,yaw)
                self.trace.append([time.monotonic(),x,y,yaw])
                target=path[index]
                error=math.hypot(target[0]-x,target[1]-y)
                command=Twist()
                if index==len(path)-1 and error<self.position_tolerance:position_reached=True
                if error < .07 and index<len(path)-1 or position_reached:
                    if index<len(path)-1:
                        index+=1;continue
                    angle=wrap(goal[2]-yaw)
                    if abs(angle)<.06:
                        return {'distance_m':distance,'duration_s':time.monotonic()-start,
                                'position_error_m':math.hypot(goal[0]-x,goal[1]-y),
                                'min_front_range_m':minimum if math.isfinite(minimum) else None,'path':path}
                    command.angular.z=math.copysign(max(.35,min(.6,1.7*abs(angle))),angle)
                else:
                    angle=wrap(math.atan2(target[1]-y,target[0]-x)-yaw)
                    command.angular.z=(math.copysign(max(.30,min(.65,2.*abs(angle))),angle)
                                       if abs(angle)>.035 else 0.)
                    if abs(angle)<.12:
                        command.linear.x=max(.08,min(.18,.7*error))*max(0.,math.cos(angle))
                if command.linear.x>0:
                    reading=self.front_distance();minimum=min(minimum,reading)
                    if reading<.40:
                        command.linear.x=0.
                        self.io.velocity.publish(command)
                        blocked=blocked or time.monotonic()
                        if time.monotonic()-blocked>3:
                            raise RuntimeError('Laser blocked the path for 3 seconds')
                        time.sleep(.05);continue
                    blocked=None
                self.io.velocity.publish(command)
                time.sleep(.05)
            raise RuntimeError('Navigation timed out')
        finally:self.io.stop()
