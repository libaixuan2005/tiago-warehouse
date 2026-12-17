"""Shortest empty travel assignment and geometric fleet reservations."""
import copy
from itertools import permutations
import math
import threading
import time

from course_warehouse.traffic import routes_conflict
from delivery_scene import parse_orders


def assign(world, poses, orders):
    tasks = parse_orders(orders)
    robots = sorted(poses)
    costs = {}
    if len(robots) != len(tasks):
        raise ValueError('Expected one live pose per order')
    for robot in robots:
        costs[robot] = {}
        for shelf in tasks:
            try:
                route = world.route(poses[robot][:2], world.goals[shelf])
                cost = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
            except RuntimeError:
                cost = math.inf
            costs[robot][shelf] = cost
    total, shelves = min((sum(costs[r][s] for r, s in zip(robots, order)), order)
                         for order in permutations(sorted(tasks)))
    if not math.isfinite(total):
        raise RuntimeError('No complete reachable assignment')
    return {r: (s, tasks[s]) for r, s in zip(robots, shelves)}, costs


class Reservations:
    def __init__(self, world, robots, event):
        self.world = world
        self.robots = tuple(robots)
        self.event = event
        self.condition = threading.Condition()
        self.poses = {}
        self.active = {}
        self.closed = False
        self.paused = False

    def update(self, robot, xy):
        with self.condition:
            self.poses[robot] = (xy, time.monotonic())
            self.condition.notify_all()

    def fresh(self):
        return all(r in self.poses and time.monotonic() - self.poses[r][1] < 3
                   for r in self.robots)

    def reserve(self, robot, station, timeout=300):
        start = time.monotonic()
        previous = None
        with self.condition:
            while not self.closed and time.monotonic() - start < timeout:
                blockers = ['localization']
                if self.fresh() and not self.paused:
                    world = copy.copy(self.world)
                    world.planner = copy.deepcopy(world.planner)
                    peers = {r: self.poses[r][0] for r in self.robots if r != robot}
                    for x, y in peers.values():
                        world.planner.rectangles.append([x, y, 1.4, 1.4])
                    try:
                        route = world.route(self.poses[robot][0], world.goals[station])
                    except RuntimeError as exc:
                        blockers = [str(exc), *peers]
                    else:
                        blockers = [r for r, xy in peers.items() if routes_conflict(
                            route, self.active.get(r, [xy]), clearance=1.08)]
                        if not blockers:
                            self.active[robot] = route
                            self.event('ROUTE_RESERVED', robot=robot, station=station,
                                       wait_s=time.monotonic() - start, path=route)
                            return route
                if blockers != previous:
                    self.event('TRAFFIC_WAIT', robot=robot, station=station, blockers=blockers,
                               wait_s=time.monotonic() - start)
                    previous = blockers
                self.condition.wait(0.5)
        raise RuntimeError(f'Reservation cancelled or expired for {robot} at {station}')

    def arrived(self, robot):
        with self.condition:
            self.active.pop(robot, None)
            self.condition.notify_all()

    def cancel(self):
        with self.condition:
            self.closed = True
            self.condition.notify_all()
