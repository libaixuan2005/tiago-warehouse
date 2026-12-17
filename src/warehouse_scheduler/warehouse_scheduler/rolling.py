"""Rolling assignment of one carton per destination, keeping dispatched work fixed."""
import math
import re

from .assignment import dispatch


def by_zone(orders):
    return {z: (r, s) for r, (s, z) in orders.items()}


class RollingDispatch:
    """Single writer. Keep an immutable commitment for each occupied dock and vehicle."""

    def __init__(self, robots, initial, window=6.):
        self.robots = set(robots)
        self.committed = dict(initial)
        self.ids = {z: 'initial-'+z for z in by_zone(initial)}
        self.pending = {}
        self.deadline = None
        self.window = window

    def validate(self, request):
        if not isinstance(request, dict) or set(request) != {'id', 'zone'}:
            raise ValueError('订单需要 id 和 zone')
        key, zone = request['id'], request['zone']
        if not isinstance(key, str) or not re.fullmatch(r'[a-zA-Z0-9_-]{1,48}', key):
            raise ValueError('订单编号格式错误')
        if not isinstance(zone, str) or zone not in ('A', 'B', 'C'):
            raise ValueError('目的地限 A、B、C')
        if key in self.ids.values():
            raise ValueError('订单编号重复')
        if zone in self.ids:
            raise ValueError('分拣台已占用')

    def plan(self, available, costs, now, request=None):
        """Propose or refresh a batch. A rejected order never changes the pending plan."""
        previous = by_zone(self.pending)
        zones = list(previous)
        if request is not None:
            self.validate(request)
            zones.append(request['zone'])
        idle = self.robots - self.committed.keys()
        stock = set(available) - {s for s, _ in self.committed.values()}
        orders, estimate = dispatch(idle, stock, zones, costs)
        current = by_zone(orders)
        changes = {z: dict(before=pair, after=current[z]) for z, pair in previous.items()
                   if pair != current[z]}
        # Counterfactual on exactly the same cost matrix, keeping earlier proposals fixed.
        fixed = None
        if previous and request is not None:
            remaining = stock - {s for _, s in previous.values()}
            leg = min((costs[r, s] + costs[s, request['zone']]
                       for r in idle - self.pending.keys() for s in remaining), default=math.inf)
            bound = max([leg] + [costs[r, s] + costs[s, z] for z, (r, s) in previous.items()])
            if math.isfinite(bound):
                fixed = bound
        if request is not None:
            self.ids[request['zone']] = request['id']
        if self.deadline is None:
            self.deadline = now + self.window
        self.pending = orders
        return dict(orders=orders, changes=changes, travel_estimate_sim_s=estimate,
                    fixed_estimate_sim_s=fixed, deadline_s=self.deadline)

    def commit(self, now):
        if self.deadline is None or now < self.deadline:
            raise RuntimeError('尚未到达发车时间')
        orders = self.pending
        self.committed.update(orders)
        self.pending = {}
        self.deadline = None
        return orders
