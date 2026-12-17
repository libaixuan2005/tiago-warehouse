"""Coordinate inspection using only the static layout, localization and RGB-D."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import threading
import time

from course_warehouse.io import FleetIO
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String

from warehouse_perception.inventory import inspect
from warehouse_planning.routes import Roadmap, estimate
from warehouse_scheduler.assignment import inspect_plan
from .scene import CROSS_GOALS, STARTS
from .journal import RunJournal
from .traffic import Traffic
from fleet import Fleet
from warehouse_map import WarehouseMap
import box_vision


def save(path, data):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    tmp.replace(path)


class Inspector(FleetIO):
    def __init__(self, robot, mission):
        super().__init__(robot, 'inventory')
        self.mission = mission
        self.nav = ''
        topic = '/warehouse/' + robot
        self.goal = self.create_publisher(String, topic+'/goal', 1)
        self.create_subscription(String, topic+'/navigation', self.status, 10)

    def status(self, msg):
        self.nav = msg.data

    def drive(self, station, route=None):
        if route is None:
            route = self.mission.traffic.reserve(self.robot, station)
        self.nav = ''
        self.goal.publish(String(data=json.dumps(dict(station=station, path=route))))

        def reached():
            if self.mission.traffic.closed or self.nav.startswith(('FAILED', 'IDLE')):
                raise RuntimeError(self.nav or '任务取消')
            return self.nav.split()[:2] == ['ARRIVED', station]

        self.wait(reached, 300, '到达 '+station)
        self.mission.traffic.arrived(self.robot)

    def survey(self, tour):
        try:
            self.wait(lambda: self.goal.get_subscription_count() > 0, 45, '导航订阅')
            for station in tour:
                if self.mission.recalled.is_set():
                    break
                self.drive(station)
                self.mission.record('AT_SHELF', robot=self.robot, station=station)
                for attempt in (1, 2):
                    folder = self.mission.folder / self.robot / f'{station}_{attempt}'
                    try:
                        status = inspect(self, self.mission.world.cfg['shelves'][station],
                                         folder, box_vision)
                    except (RuntimeError, TimeoutError) as exc:
                        status = dict(state='uncertain', reason=str(exc))
                    self.mission.record('OBSERVED', station=station, robot=self.robot,
                                        attempt=attempt, **status)
                    if status['state'] != 'uncertain':
                        break
                self.mission.update_stock(station, robot=self.robot, **status)
                if self.mission.mode == 'patrol' and status['state'] != 'empty':
                    self.mission.incident(self.robot, station, status)
        except Exception as exc:
            self.mission.record('INSPECTOR_ERROR', robot=self.robot, reason=str(exc))
            self.mission.traffic.cancel()
            raise
        finally:
            if rclpy.ok():
                self.goal.publish(String(data='stop'))
                self.stop()


class Mission(Fleet):
    def __init__(self):
        Node.__init__(self, 'warehouse_mission_v2')
        self.folder = Path(self.declare_parameter('run_dir', '').value)
        self.folder.mkdir(parents=True)
        self.mode = self.declare_parameter('mode', 'audit').value
        self.policy = self.declare_parameter('traffic', 'geometric').value
        self.tracking = self.declare_parameter('tracking', 'rule').value
        self.policy_hash = None
        if self.tracking == 'ppo':
            from warehouse_planning.ppo import SegmentPPO
            self.policy_hash = SegmentPPO().sha256
        zones = self.declare_parameter('zones', 'A,B,C').value
        self.zones = [s.strip().upper() for s in zones.split(',')]
        self.world = WarehouseMap(Path(self.declare_parameter('layout', '').value))
        self.world.roadmap = Roadmap(self.world.planner)
        self.robots = ('robot1', 'robot2', 'robot3')[:self.declare_parameter('robots', 3).value]
        self.offer_seconds = self.declare_parameter('offer_seconds',0.).value
        self.offer = {}
        self.declined = None
        self.offer_changed = threading.Event()
        self.create_subscription(String,'/warehouse/v2/unavailable',self.unavailable,10)
        self.width = self.declare_parameter('width', 0).value
        self.sources = self.declare_parameter('sources', '').value.split(',')
        self.sources = self.sources if self.sources != [''] else []
        self.withdraw = self.declare_parameter('withdraw', '').value
        self.return_home = self.declare_parameter('return_home', False).value
        self.patrol_action = self.declare_parameter('patrol_action', 'continue').value
        self.series = bool(self.offer_seconds or self.width or self.sources or self.withdraw or len(self.robots)<3
                           or len(self.zones)>len(set(self.zones)))
        self.start = time.monotonic()
        self.lock = threading.RLock()
        self.headings = {}
        self.last_sample = {}
        self.metrics_start = self.metrics_end = None
        self.batch_stamp = None
        self.fault_start = self.declare_parameter('fault_start', -1.).value
        self.fault_duration = self.declare_parameter('fault_duration', 6.).value
        self.injecting = self.allowed = False
        self.released_items = {}
        self.inventory = {s: dict(state='unknown') for s in self.world.cfg['shelves']}
        self.delay = self.declare_parameter('leader_delay', 0.).value
        self.traffic = Traffic(self.world, self.robots, self.record,
                               timed=self.policy == 'timed', clock=self.now, headings=self.headings)
        self.status = self.create_publisher(String, '/warehouse/v2/events', 50)
        self.inbox = None
        if self.declare_parameter('online', False).value:
            from .online import OrderInbox
            self.inbox = OrderInbox(self)
            self.create_subscription(String, '/warehouse/v2/orders', self.inbox.receive, 20)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.recalled = threading.Event()
        self.waiting = {}
        self.reports = self.create_publisher(String, '/report',
            QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/warehouse/v2/control', self.control, 10)
        self.last_seen = {}
        self.stock_pub = self.create_publisher(String, '/warehouse/v2/inventory', qos)
        self.permit = self.create_publisher(Bool, '/warehouse/fleet/permit', 1)
        self.create_timer(.15, self.publish_permit)
        if self.traffic.timed:
            self.leases = self.create_publisher(String, '/warehouse/v2/leases', 1)
            self.create_timer(.10, self.renew)
        self.detours = {}
        self.create_timer(.2, self.try_detours)
        for robot in self.robots:
            base = '/warehouse/'+robot
            self.detours[robot] = self.create_publisher(String, base+'/detour', 5)
            self.create_subscription(String, base+'/obstruction',
                                     lambda msg, r=robot: self.obstruction(r, msg), 5)
            self.create_subscription(PoseStamped, base+'/pose',
                                     lambda msg, r=robot: self.pose(r, msg), 1)
            self.create_subscription(String, base+'/navigation',
                                     lambda msg, r=robot: self.navigation(r, msg), 10)
        self.create_subscription(String, '/warehouse_sim/contact_metrics', self.contacts, 10)
        self.journal = RunJournal(self.folder)

    def record(self, phase, **fields):
        with self.lock:
            data = dict(phase=phase, elapsed_s=time.monotonic()-self.start,
                        sim_s=self.now(), **fields)
            line = json.dumps(data, ensure_ascii=False, allow_nan=False)
            self.journal.append('events.jsonl', line)
            self.status.publish(String(data=line))
            self.get_logger().info(line)

    def pose(self, robot, msg):
        q = msg.pose.orientation
        p = msg.pose.position
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if (msg.header.frame_id != 'course_map' or not -.1 <= self.now()-stamp < 2
                or not all(math.isfinite(n) for n in (p.x, p.y, q.z, q.w))):
            return
        if self.injecting and robot == 'robot2':
            return
        self.last_seen[robot] = stamp
        yaw = self.headings[robot] = 2*math.atan2(q.z, q.w)
        super().pose(robot, msg)
        if stamp >= self.last_sample.get(robot, -1.) + .20:
            self.last_sample[robot] = stamp
            self.journal.append('poses.jsonl', json.dumps(
                [round(stamp, 3), robot, round(p.x, 4), round(p.y, 4), round(yaw, 4)]))

    def publish_permit(self):
        # Drop only the scheduler's copy. The watchdog has no injection flag.
        now = self.now()
        lost = (self.batch_stamp is not None and self.fault_start >= 0 and
                self.fault_start <= now-self.batch_stamp < self.fault_start+self.fault_duration)
        if lost != self.injecting:
            self.injecting = lost
            self.record('POSE_DROP_START' if lost else 'POSE_DROP_END', robot='robot2')
        with self.traffic.condition:
            good = all(now-self.last_seen.get(r, -math.inf) < .60 for r in self.robots)
            allowed = good and self.traffic.fresh() and not self.traffic.closed
            if self.traffic.paused == allowed:
                self.traffic.paused = not allowed
                self.traffic.condition.notify_all()
        if self.allowed != allowed:
            self.allowed = allowed
            self.record('MOTION_PERMITTED' if allowed else 'MOTION_PAUSED')
        self.permit.publish(Bool(data=allowed))

    def control(self, msg):
        command = {'继续':'continue', '返航':'return'}.get(msg.data.strip(),msg.data.strip())
        if self.mode != 'patrol' or command not in ('continue','return'):
            return
        with self.lock:
            if command == 'return':
                self.recalled.set()
            for wait in self.waiting.values():
                wait.set()
            self.record('PATROL_CONTROL', action=command, robots=list(self.waiting))

    def incident(self, robot, station, row):
        gate = threading.Event()
        with self.lock:
            self.waiting[robot] = gate
            report = dict(robot=robot, station=station, category=row.get('category','uncertain'),
                          position=row.get('position', self.world.goals[station][:2]),
                          frame='course_map', stamp=self.now(), confidence=row.get('confidence'))
            self.record('REPORTED', **report)
            self.reports.publish(String(data=json.dumps(report)))
        try:
            if self.patrol_action == 'return':
                self.control(String(data='return'))
            elif self.patrol_action == 'wait' and not self.recalled.is_set():
                if not gate.wait(150):
                    self.record('PATROL_TIMEOUT',robot=robot)
                    self.control(String(data='return'))
            self.record('PATROL_DECISION', robot=robot,
                        action='return' if self.recalled.is_set() else 'continue')
        finally:
            with self.lock:
                self.waiting.pop(robot,None)

    def unavailable(self,msg):
        robot = msg.data.strip()
        with self.lock:
            if robot not in self.offer or self.declined:
                self.record('WITHDRAW_REJECTED',robot=robot,reason='不在可移交阶段')
                return
            self.declined = robot
            self.offer_changed.set()

    def offer_orders(self,batch,inject=''):
        if not inject and not self.offer_seconds:
            return None
        with self.lock:
            self.offer_changed.clear()
            self.offer = batch
            self.declined = None
            self.record('DISPATCH_OFFER',orders=batch,window_s=self.offer_seconds)
        if inject:
            self.unavailable(String(data=next(iter(batch)) if inject=='auto' else inject))
        else:
            self.offer_changed.wait(self.offer_seconds)
        with self.lock:
            self.offer = {}
            if inject and self.declined is None:
                raise ValueError('指定退出车辆不在本批派单中')
            return self.declined

    def go_home(self, robots=None):
        final = robots is None
        robots = self.robots if final else robots
        self.record('RETURN_START' if final else 'CLEAR_STATION',robots=list(robots))
        def park(robot):
            io = Inspector(robot, self)
            try:
                io.wait(lambda: io.goal.get_subscription_count()>0, 30, '返航订阅')
                io.drive('home')
                with self.traffic.condition:
                    xy = self.traffic.poses[robot][0]
                error = math.dist(xy, STARTS[robot][:2])
                if error > .07:
                    raise RuntimeError('返航位置偏差过大 '+robot)
                self.record('PARKED' if final else 'STANDBY', robot=robot, error_m=error, position=xy)
            except Exception:
                self.traffic.cancel()
                raise
            finally:
                io.stop()
                io.close()
        with ThreadPoolExecutor(max_workers=len(self.robots)) as pool:
            list(pool.map(park,robots))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def renew(self):
        now = self.now()
        # Test-only disturbance, hidden from the window predictor.
        pause = (self.mode == 'crossing' and self.batch_stamp is not None and
                 4. <= now-self.batch_stamp < 4.+self.delay)
        passes = self.traffic.passes('robot1' if pause else None)
        self.leases.publish(String(data=json.dumps([now, passes])))

    def obstruction(self, robot, msg):
        try:
            data = json.loads(msg.data)
            face = list(map(float, data['face']))
            if self.traffic.hold(robot, data['station'], int(data['ticket']),face,int(data['scans'])):
                x0,y0,x1,y1 = face
                report = dict(robot=robot, station=data['station'],category='blocked_aisle',
                              position=[(x0+x1)/2,(y0+y1)/2],frame='course_map',stamp=self.now())
                self.reports.publish(String(data=json.dumps(report)))
                self.record('REPORTED', **report)
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            self.get_logger().warning(f'障碍物观测格式错误 {exc}')

    def try_detours(self):
        for robot in tuple(self.traffic.pending):
            result = self.traffic.reroute(robot)
            if result:
                self.detours[robot].publish(String(data=json.dumps(result)))

    def navigation(self, robot, msg):
        super().navigation(robot, msg)
        if msg.data.startswith(('SCANNING ', 'MOVING ')):
            phase, station, *_ = msg.data.split()
            self.record('LASER_STOP' if phase == 'SCANNING' else 'MOVEMENT',
                        robot=robot, station=station)
        if msg.data.startswith(('FAILED', 'IDLE')):
            with self.traffic.condition:
                self.traffic.pending.pop(robot, None)

    def update_stock(self, station=None, **status):
        with self.lock:
            if station:
                self.inventory[station].update(status, stamp=self.now())
            document = dict(frame='course_map', shelves=self.inventory)
            save(self.folder/'inventory.json', document)
            self.stock_pub.publish(String(data=json.dumps(document, ensure_ascii=False)))

    def costs(self):
        with self.traffic.condition:
            if not self.traffic.condition.wait_for(self.traffic.fresh, timeout=90):
                raise RuntimeError('缺少有效定位')
            poses = {r: (*v[0], self.headings[r]) for r, v in self.traffic.poses.items()}
            closures = list(self.traffic.closures)
        goals = self.world.goals
        costs = {}
        for a, p in {**poses, **goals}.items():
            for b, q in goals.items():
                if a == b:
                    continue
                try:
                    path = self.world.roadmap.route(p, q, closures=closures)
                    costs[a, b] = estimate(path, p[2])
                except RuntimeError:
                    costs[a, b] = math.inf
        return costs

    def survey(self):
        self.update_stock()
        costs = self.costs()
        self.batch_stamp = self.now()
        plan, estimate_s = inspect_plan(self.robots, self.inventory, costs)
        self.record('TOURS', plan=plan, estimated_sim_s=estimate_s)
        inspectors = []
        try:
            for robot in self.robots:
                inspectors.append(Inspector(robot, self))
            with ThreadPoolExecutor(max_workers=3) as pool:
                jobs = [pool.submit(io.survey, plan[io.robot]) for io in inspectors]
                try:
                    for job in jobs:
                        job.result()
                except BaseException:
                    self.traffic.cancel()
                    raise
        finally:
            for io in inspectors:
                io.close()
        self.update_stock()
        self.audit = dict(shelves={s: row.copy() for s, row in self.inventory.items()},
                          sim_s=self.now()-self.batch_stamp, plan=plan, frame='course_map')
        save(self.folder/'audit.json', self.audit)
        counts = {k: sum(v['state'] == k for v in self.inventory.values())
                  for k in ('unknown', 'empty', 'available', 'uncertain')}
        self.record('AUDIT_DONE', counts=counts)
        if (counts['unknown'] and not self.recalled.is_set()) or counts['uncertain']:
            raise RuntimeError('存在未确认货架，请检查相机证据')

    def crossing(self):
        """Use normal navigation and reservation with reproducible request priority."""
        clients = {}

        def drive(io, route=None):
            target = CROSS_GOALS[io.robot]
            try:
                io.drive(target, route)
                self.record('DOCKED', robot=io.robot, station=target)
            except Exception:
                self.traffic.cancel()
                raise
            finally:
                io.stop()

        try:
            for robot in self.robots:
                clients[robot] = Inspector(robot, self)
            for io in clients.values():
                io.wait(lambda: io.goal.get_subscription_count() > 0, 45, '导航订阅')
            with self.traffic.condition:
                if not self.traffic.condition.wait_for(self.traffic.fresh, timeout=90):
                    raise RuntimeError('路口测试等待定位超时')
            self.batch_stamp = self.now()
            self.record('CROSS_START', policy=self.policy, goals=CROSS_GOALS, leader_delay=self.delay)
            first = self.traffic.reserve('robot1', CROSS_GOALS['robot1'])
            with ThreadPoolExecutor(max_workers=3) as pool:
                jobs = [pool.submit(drive, io, first if robot == 'robot1' else None)
                        for robot, io in clients.items()]
                for job in jobs:
                    job.result()
        finally:
            for io in clients.values():
                io.close()

    def run(self):
        success, error, delivered = False, None, {}
        try:
            if self.mode == 'deliver' and (not 1 <= len(self.zones) <= 9
                                           or not set(self.zones) <= set('ABC')):
                raise ValueError('目的地限 A、B、C，每轮最多九箱')
            if self.mode == 'crossing':
                self.crossing()
            else:
                self.survey()
            if self.mode == 'deliver':
                from .fulfillment import deliver
                if self.series:
                    from .series import run_series
                    run_series(self, delivered)
                else:
                    deliver(self, delivered)
            if self.mode == 'patrol' or self.return_home:
                self.go_home()
            if not self.metrics_end or any(self.metrics_end.get(k) != 0 for k in (
                    'robot_collision_events', 'static_obstacle_collision_events')):
                raise RuntimeError('缺少碰撞统计或发生了碰撞')
            success = True
        except Exception as exc:
            error = str(exc)
            self.record('FAILED', reason=error)
        finally:
            self.traffic.cancel()
        result = dict(mode=self.mode, traffic=self.policy, success=success, error=error, deliveries=delivered,
                      robots=list(self.robots), series=self.series, sources=self.sources,
                      online=self.inbox is not None, initial_zones=self.zones, tracking=self.tracking,
                      policy_sha256=self.policy_hash,
                      road_blocks=len(self.traffic.closures),
                      return_home=self.return_home or self.mode=='patrol', recalled=self.recalled.is_set(),
                      fault_start=self.fault_start, fault_duration=self.fault_duration,
                      contacts=self.metrics_end,
                      duration_sim_s=self.now()-self.batch_stamp if self.batch_stamp else None)
        self.record('MISSION_DONE', **result)
        self.journal.close()
        save(self.folder/'summary.json', result)
        return success


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    mission = Mission()
    executor = SingleThreadedExecutor()
    executor.add_node(mission)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        return 0 if mission.run() else 1
    except KeyboardInterrupt:
        return 130
    finally:
        mission.traffic.cancel()
        executor.shutdown()
        thread.join(timeout=5)
        if not mission.journal.closed:
            mission.journal.close()
        mission.destroy_node()
        rclpy.try_shutdown()
