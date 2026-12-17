"""Reserve remaining path corridors, release the traversed part using live poses."""
import math
import time

from course_warehouse.traffic import routes_conflict
from warehouse_planning.windows import schedule, stop_reason, occupancy, BRAKE_MARGIN
from . import legacy  # noqa: F401
from dispatch import Reservations


class Traffic(Reservations):
    def __init__(self, world, robots, event, *, timed=False, clock=time.monotonic, headings=None):
        super().__init__(world, robots, event)
        self.timed = timed
        self.clock = clock
        self.headings = headings if headings is not None else {}
        self.slots = {}
        self.closures = []
        self.last_request = {}
        self.pending = {}

    def goal(self, robot, station):
        if station == 'home':
            from .scene import STARTS
            return STARTS[robot]
        return self.world.goals[station]

    def _plan(self, robot, station):
        """Check and commit the full replacement under the same reservation lock."""
        if not self.fresh() or self.paused or self.closed:
            return None, ['localization']
        peers = {r: self.poses[r][0] for r in self.robots if r != robot}
        extra = dict(closures=self.closures) if self.closures else {}
        if station == 'home':
            extra['docking'] = False
        try:
            path = self.world.roadmap.route(
                self.poses[robot][0], self.goal(robot, station), peers.values(), **extra)
        except RuntimeError as exc:
            return None, [str(exc)]
        if self.timed:
            now = self.clock()
            others = [(r, self.active.get(r, [xy]), self.headings.get(r, 0.), self.slots.get(r))
                      for r, xy in peers.items()]
            slot, windows, blockers = schedule(path, self.headings.get(robot, 0.), now, others)
            if blockers:
                return None, blockers
            self.slots[robot] = slot
            self.event('SCHEDULED', robot=robot, station=station, windows=windows,
                       launch_s=slot.launch, key=slot.key)
        else:
            waiting = [r for r, xy in peers.items() if routes_conflict(
                path, self.active.get(r, [xy]), clearance=1.08)]
            if waiting:
                return None, waiting
        self.active[robot] = list(path)
        return path, []

    def passes(self, delayed=None):
        """Reconfirm progress against live routes before renewing short motion leases."""
        with self.condition:
            if self.closed or self.paused or not self.fresh():
                return {}
            now = self.clock()
            live = {r: (slot, self.active[r]) for r, slot in self.slots.items()}
            grants = {}
            for robot, (slot, path) in live.items():
                reason = 'test_delay' if robot == delayed else stop_reason(slot, now, path, live)
                # A leader may have stopped for a newly discovered obstacle or completed
                # its trip. Its parked footprint remains occupied even without a slot.
                for other in self.robots:
                    if other not in live:
                        hit = occupancy(path, [self.poses[other][0]])
                        if hit is not None and hit[0] <= BRAKE_MARGIN:
                            reason = 'parked:'+other
                if reason != slot.reason:
                    self.event('SLOT_HOLD' if reason else 'SLOT_OPEN', robot=robot,
                               reason=reason or slot.reason, key=slot.key)
                    slot.reason = reason
                grants[robot] = [slot.key, reason]
            return grants

    def arrived(self, robot):
        with self.condition:
            self.slots.pop(robot, None)
            super().arrived(robot)

    def hold(self, robot, station, ticket, face, sample_count):
        """Claim only the stopped base and remember a conservative laser obstacle."""
        with self.condition:
            old = self.active.get(robot)
            if (self.closed or not old or robot in self.pending or (station != 'home' and station not in self.world.goals)
                    or ticket <= self.last_request.get(robot, -1)
                    or math.dist(old[-1], self.goal(robot, station)[:2]) > .01):
                return False
            x, y = self.poses[robot][0]
            x0, y0, x1, y1 = face
            if not (x0 <= x1 and y0 <= y1 and all(math.isfinite(v) for v in face)
                    and math.hypot(max(x0-x, 0., x-x1), max(y0-y, 0., y-y1)) < 2.8):
                return False
            # A single scan sees only the front or two adjacent sides. Allow
            # for hidden depth on the far side, then inflate for the base.
            pad = self.world.planner.radius + .15
            depth = .55
            bounds = (x0-pad-(depth if x > x1 else 0), y0-pad-(depth if y > y1 else 0),
                      x1+pad+(depth if x < x0 else 0), y1+pad+(depth if y < y0 else 0))
            self.closures.append(bounds)
            self.slots.pop(robot, None)
            self.active[robot] = [(x, y)]
            self.last_request[robot] = ticket
            self.pending[robot] = (station, ticket, time.monotonic(), None)
            self.event('ROAD_BLOCKED', robot=robot, station=station, ticket=ticket,
                       face=face, forbidden=bounds, scans=sample_count, old_path=old)
            self.condition.notify_all()
            return True

    def reroute(self, robot):
        # Called by a nonblocking ROS timer so localization and permits stay live.
        with self.condition:
            if robot not in self.pending or self.closed:
                return None
            station, ticket, start, previous = self.pending[robot]
            elapsed = time.monotonic()-start
            path, blockers = self._plan(robot, station)
            if not path:
                if blockers != previous:
                    self.event('DETOUR_WAIT', robot=robot, station=station, blockers=blockers)
                    self.pending[robot] = (station, ticket, start, blockers)
                return None
            del self.pending[robot]
            response = dict(station=station, ticket=ticket, path=path)
            self.event('RESERVED', robot=robot, wait_wall_s=round(elapsed, 3), **response)
            return response

    def update(self, robot, xy):
        with self.condition:
            route = self.active.get(robot)
            if route:
                while len(route) > 2 and math.dist(xy, route[1]) < .10:
                    route.pop(0)
                route[0] = xy
            super().update(robot, xy)

    def reserve(self, robot, station, timeout=270):
        start = time.monotonic()
        previous = None
        with self.condition:
            while not self.closed and time.monotonic() - start < timeout:
                route, blockers = self._plan(robot, station)
                if route:
                    self.event('RESERVED', robot=robot, station=station, path=route,
                               wait_wall_s=round(time.monotonic()-start, 3))
                    return route
                if blockers != previous:
                    self.event('TRAFFIC_WAIT', robot=robot, station=station, blockers=blockers)
                    previous = blockers
                self.condition.wait(.25)
        raise RuntimeError(f'{robot} 预约取消或超时 {station}')
