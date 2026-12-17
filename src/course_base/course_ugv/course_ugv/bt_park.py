#!/usr/bin/env python3
"""Lab13: reactive priority BT, asynchronous Nav2 actions and shared Blackboard.

Reuse Lab12's validated configuration, detection filter, TF reports and the
BasicNavigator action client. Do not call blocking goToPose/cancelTask in a tick.
The only source of navigation success is NavigateToPose's terminal result.
"""
import json
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
import py_trees as pt
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from course_ugv.patrol_system import PatrolFSM, select_targets

Status = pt.common.Status


class Navigation:
    """One owned action at a time, including goal-acceptance and cancel races."""
    def __init__(self, node):
        self.node = node
        self.task = None

    def start(self, role, point):
        if self.task is not None:
            raise RuntimeError('Previous Nav2 action has not reached a terminal state')
        self.task = dict(role=role, point=list(point), start=time.monotonic(),
                         send=None, handle=None, result=None, cancel=None,
                         cancel_at=None, outcome=None)
        event = {'patrol': 'patrol_goal', 'home': 'home_goal', 'dock': 'dock_goal'}.get(role, 'navigation_goal')
        self.node._event(event, goal=list(point), role=role)

    def cancel(self):
        if self.task is not None and self.task['cancel_at'] is None:
            self.task['cancel_at'] = time.monotonic()
            self.node._event('cancel_requested', role=self.task['role'])

    def poll(self):
        t = self.task
        if t is None:
            return 'idle'
        if t['outcome']:
            return t['outcome']
        if t['send'] is None:
            if t['cancel_at'] is not None:
                t['outcome'] = 'canceled_before_send'
                return t['outcome']
            if self.node.nav_to_pose_client.server_is_ready():
                goal = NavigateToPose.Goal()
                goal.pose = self.node._make_goal(*t['point'])
                t['send'] = self.node.nav_to_pose_client.send_goal_async(goal)
        if t['send'] is not None and t['handle'] is None and t['send'].done():
            t['handle'] = t['send'].result()
            if t['handle'] is None or not t['handle'].accepted:
                t['outcome'] = 'rejected'
                return t['outcome']
            t['result'] = t['handle'].get_result_async()
            self.node._event('goal_accepted', role=t['role'])
        if t['result'] is not None and t['result'].done():
            result = t['result'].result()
            code = result.status if result is not None else None
            t['outcome'] = {GoalStatus.STATUS_SUCCEEDED: 'succeeded',
                            GoalStatus.STATUS_CANCELED: 'canceled'}.get(code, 'failed')
            return t['outcome']
        if t['cancel_at'] is not None:
            if t['handle'] is not None and t['cancel'] is None:
                t['cancel'] = t['handle'].cancel_goal_async()
            if time.monotonic()-t['cancel_at'] > 8.:
                raise RuntimeError('Nav2 cancellation did not finish; no new goal will be sent')
        elif time.monotonic()-t['start'] > self.node.config['waypoint_timeout']:
            self.cancel()
            raise RuntimeError('Navigation deadline exceeded; cancel requested, mission stopped')
        return 'running'

    def consume(self):
        outcome = self.poll()
        if outcome in ('running', 'idle'):
            raise RuntimeError('Cannot consume an unfinished Nav2 action')
        self.task = None
        return outcome


class Leaf(pt.behaviour.Behaviour):
    def __init__(self, name, node):
        super().__init__(name)
        self.node = node
        self.bb = self.attach_blackboard_client(name=name, namespace='/lab13')
        for key in node.blackboard_keys:
            self.bb.register_key(key=key, access=pt.common.Access.WRITE)


class IsAnomalyDetected(Leaf):
    def update(self):
        node = self.node
        cached = node.pending
        if cached is None:
            return Status.FAILURE
        age = (node.get_clock().now().nanoseconds/1e9
               - cached['source_stamp'][0]-cached['source_stamp'][1]/1e9)
        node.pending = None
        if not -.2 <= age <= node.config['detection_max_age']:
            return Status.FAILURE
        self.bb.targets = cached
        self.bb.anomaly_active = True
        node.armed = False
        node.state = 'REACT'
        node._event('anomaly_selected')
        return Status.SUCCESS


class Report(Leaf):
    def initialise(self):
        self.deadline = time.monotonic()+13.
        self.node.navigation.cancel()

    def update(self):
        node = self.node
        nav = node.navigation
        # The action result must be terminal before reporting and starting the hold.
        if nav.task is not None:
            if nav.poll() == 'running':
                return Status.RUNNING
            outcome = nav.consume()
            node._event('navigation_preempted', result=outcome)
        pose = node._robot_pose()
        if pose is None:
            if time.monotonic() > self.deadline:
                raise RuntimeError('No fresh map -> robot TF for anomaly report')
            return Status.RUNNING
        detected = self.bb.targets
        node.last_report = time.monotonic()
        node.report_count += 1
        payload = dict(event_id=node.report_count,
                       stamp=node.get_clock().now().nanoseconds/1e9, wall_stamp=time.time(),
                       classes=[h[0] for h in detected['hits']], scores=[h[1] for h in detected['hits']],
                       robot_x=pose[0], robot_y=pose[1], robot_yaw=pose[2],
                       frame_id=node.config['global_frame'],
                       coordinate_role='robot_pose_at_response_not_object_position',
                       source_stamp=detected['source_stamp'], loop=node.lap,
                       waypoint_index=self.bb.waypoint_index, decision='behaviour_tree')
        encoded = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        node.report_pub.publish(String(data=encoded))
        node.get_logger().info('[REPORT] '+encoded)
        node._event('report', classes=payload['classes'])
        return Status.SUCCESS


class PauseAndResume(Leaf):
    def initialise(self):
        self.until = time.monotonic()+self.node.config['react_seconds']
        self.node._event('pause_started', duration_s=self.node.config['react_seconds'])

    def update(self):
        if time.monotonic() < self.until:
            return Status.RUNNING
        self.bb.anomaly_active = False
        self.bb.targets = None
        self.node.state = 'PATROL'
        self.node._event('resume_same_waypoint')
        return Status.SUCCESS


class AllWaypointsDone(Leaf):
    def update(self):
        return Status.SUCCESS if self.bb.patrol_done else Status.FAILURE


class Drive(Leaf):
    role = 'patrol'

    def update(self):
        node = self.node
        if self.role == 'home' and self.bb.home_reached:
            return Status.SUCCESS
        node.state = 'RETURN_HOME' if self.role == 'home' else 'PATROL'
        if node.navigation.task is None:
            point = node.config['home_pose'] if self.role == 'home' else self.bb.waypoints[self.bb.waypoint_index]
            node.navigation.start(self.role, point)
        if node.navigation.task['role'] != self.role:
            raise RuntimeError('Cannot replace a live navigation action')
        result = node.navigation.poll()
        if result == 'running':
            return Status.RUNNING
        result = node.navigation.consume()
        node._event('home_result' if self.role == 'home' else 'navigation_result', result=result)
        if result != 'succeeded':
            node.failed_goals += 1
            raise RuntimeError(f'{self.role} navigation ended with {result}; waypoint not advanced')
        if self.role == 'home':
            self.bb.home_reached = True
            node.state = 'DONE'
            node._event('done')
        else:
            node.completed_goals += 1
            self.bb.waypoint_index += 1
            if self.bb.waypoint_index == len(self.bb.waypoints):
                node.lap += 1
                if node.config['loops'] and node.lap >= node.config['loops']:
                    self.bb.patrol_done = True
                else:
                    self.bb.waypoint_index = 0
            node.index = self.bb.waypoint_index
            node._event('waypoint_advanced')
        return Status.SUCCESS

    def terminate(self, new_status):
        if (new_status == Status.INVALID and self.status == Status.RUNNING
                and self.node.navigation.task is not None
                and self.node.navigation.task['role'] == self.role):
            self.node.navigation.cancel()


class Patrol(Drive):
    pass


class GoHome(Drive):
    role = 'home'


class ParkBT(PatrolFSM):
    blackboard_keys = ['waypoints', 'waypoint_index', 'targets', 'anomaly_active',
                       'patrol_done', 'home_reached']

    def __init__(self, node_name='bt_park'):
        super().__init__(node_name)
        self.declare_parameter('home_pose', self.config['initial_pose'])
        self.declare_parameter('artifact_dir', '')
        self.config['home_pose'] = list(self.get_parameter('home_pose').value)
        import math
        if len(self.config['home_pose']) != 3 or not all(math.isfinite(v) for v in self.config['home_pose']):
            raise ValueError('home_pose must contain three finite values')
        self.bb = pt.blackboard.Client(name='ParkBT', namespace='/lab13')
        for key in self.blackboard_keys:
            self.bb.register_key(key=key, access=pt.common.Access.WRITE)
        self.bb.waypoints = self.waypoints
        self.bb.waypoint_index = 0
        self.bb.targets = None
        self.bb.anomaly_active = self.bb.patrol_done = self.bb.home_reached = False
        self.navigation = Navigation(self)
        # Reactive selector rechecks the highest priority every tick. Memory in
        # the anomaly sequence commits to report + pause once detection succeeds.
        self.root = pt.composites.Selector('ParkRoot', memory=False, children=[
            pt.composites.Sequence('Anomaly', memory=True, children=[
                IsAnomalyDetected('IsAnomalyDetected', self), Report('Report', self),
                PauseAndResume('PauseAndResume', self)]),
            pt.composites.Sequence('ReturnHome', memory=True, children=[
                AllWaypointsDone('AllWaypointsDone', self), GoHome('GoHome', self)]),
            Patrol('Patrol', self)])
        self.tree = pt.trees.BehaviourTree(self.root)
        self.visitor = pt.visitors.SnapshotVisitor()
        self.tree.visitors.append(self.visitor)
        self.tree.setup()
        self.tick_count = 0
        self.last_branch = None
        self.bt_pub = self.create_publisher(String, '/bt_state',
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        directory = self.get_parameter('artifact_dir').value
        self.artifacts = Path(directory) if directory else None
        self.tick_log = None
        if self.artifacts:
            self.artifacts.mkdir(parents=True, exist_ok=True)
            self.tick_log = (self.artifacts/'ticks.jsonl').open('w')

    def _on_detect(self, message):
        # Only filter/cache in this callback, including during the return journey.
        if self.state not in ('PATROL', 'REACT', 'RETURN_HOME'):
            return
        age = (self.get_clock().now().nanoseconds/1e9
               - message.header.stamp.sec-message.header.stamp.nanosec/1e9)
        if not -.2 <= age <= self.config['detection_max_age']:
            return
        now = time.monotonic()
        hits = select_targets(message, self.allowed, self.config['min_score'])
        if not self.armed and (now-self.last_seen >= self.config['rearm_after']
                               and now-self.last_report >= self.config['report_cooldown']):
            self.armed = True
        if hits:
            self.last_seen = now
            if self.state != 'REACT' and self.armed and self.pending is None:
                self.pending = {'hits': hits, 'source_stamp': [message.header.stamp.sec, message.header.stamp.nanosec]}

    def snapshot(self, tick_duration):
        self.tick_count += 1
        chosen = self.root.current_child.name if self.root.current_child else 'None'
        nodes = [dict(name=n.name, parent=n.parent.name if n.parent else None,
                      status=n.status.name, visited=n.id in self.visitor.visited)
                 for n in self.root.iterate()]
        data = dict(tick=self.tick_count, stamp=self.get_clock().now().nanoseconds/1e9,
                    wall_stamp=time.time(), state=self.state, branch=chosen, nodes=nodes,
                    tick_duration_s=tick_duration,
                    blackboard={key: self.bb.get(key) for key in self.blackboard_keys},
                    reports=self.report_count, completed_goals=self.completed_goals,
                    failed_goals=self.failed_goals,
                    navigation_role=self.navigation.task['role'] if self.navigation.task else None)
        encoded = json.dumps(data, ensure_ascii=False, allow_nan=False)
        self.bt_pub.publish(String(data=encoded))
        if self.tick_log:
            self.tick_log.write(encoded+'\n')
            self.tick_log.flush()
        if self.artifacts and chosen != self.last_branch:
            self.write_dot(nodes, self.artifacts/f'tree_{self.tick_count:04d}_{chosen}.dot')
        self.last_branch = chosen

    @staticmethod
    def write_dot(nodes, destination):
        colors = dict(INVALID='#eeeeee', RUNNING='#ffe082', SUCCESS='#b9e4c9', FAILURE='#ffcdd2')
        lines = ['digraph ParkBT {', 'graph [rankdir=TB];', 'node [shape=box, style=filled];']
        for n in nodes:
            label = f"{n['name']}\\n{n['status']}"+(' [ticked]' if n['visited'] else '')
            lines.append(f'"{n["name"]}" [label="{label}",fillcolor="{colors[n["status"]]}"];')
            if n['parent']:
                lines.append(f'"{n["parent"]}" -> "{n["name"]}";')
        destination.write_text('\n'.join(lines+['}'])+'\n')

    def prepare_mission(self):
        """Optional startup hook for extensions, before any navigation goal."""

    def before_tick(self):
        """Optional non-blocking health check for extensions."""

    def run(self):
        self._event('waiting_for_navigation')
        deadline = time.monotonic()+self.config['startup_timeout']
        self._wait_active('amcl', deadline)
        while rclpy.ok() and not self.initial_pose_received and time.monotonic() < deadline:
            if self.config['initialize_pose']:
                self.setInitialPose(self._make_goal(*self.config['initial_pose']))
            end = time.monotonic()+1.
            while rclpy.ok() and not self.initial_pose_received and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=.05)
        if not rclpy.ok():
            raise ExternalShutdownException()
        if not self.initial_pose_received:
            raise RuntimeError('AMCL initial pose timeout')
        self._wait_active('bt_navigator', deadline)
        self.prepare_mission()
        self.state = 'PATROL'
        self.pending = None
        self._event('bt_started')
        while rclpy.ok() and self.state != 'DONE':
            next_tick = time.monotonic()+.1
            start = time.monotonic()
            self.before_tick()
            self.tree.tick()
            self.snapshot(time.monotonic()-start)
            while rclpy.ok() and time.monotonic() < next_tick:
                rclpy.spin_once(self, timeout_sec=min(.01, max(0., next_tick-time.monotonic())))
        self.get_logger().info(f'[DONE] BT patrol {self.completed_goals} waypoints + home; {self.report_count} reports')

    def destroy_node(self):
        if getattr(self, 'tick_log', None):
            self.tick_log.close()
        super().destroy_node()


def run_node(node_class, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = node_class()
        node.run()
        if node.config['keep_alive']:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            if node is not None:
                node.state = 'ERROR'
                node._event('error')
            raise
    finally:
        if node is not None:
            if rclpy.ok():
                node.navigation.cancel()
                end = time.monotonic()+2.
                while node.navigation.task is not None and time.monotonic() < end:
                    if node.navigation.poll() != 'running':
                        break
                    rclpy.spin_once(node, timeout_sec=.02)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    run_node(ParkBT, args)


if __name__ == '__main__':
    main()
