"""Visibility-graph search for rectangular aisles and straight final docking."""
import heapq
import math


def intersects(a, b, bounds):
    """Closed segment vs. inflated axis-aligned obstacle."""
    lo, hi = 0., 1.
    for p, q, lower, upper in zip(a, b, bounds[:2], bounds[2:]):
        if p == q:
            if not lower <= p <= upper:
                return False
            continue
        first, last = (lower-p)/(q-p), (upper-p)/(q-p)
        lo, hi = max(lo, min(first, last)), min(hi, max(first, last))
        if lo > hi:
            return False
    return True


class Roadmap:
    def __init__(self, grid):
        self.grid = grid
        self.rects = []
        corners = []
        for x, y, w, h in grid.rectangles:
            dx, dy = w/2 + grid.radius, h/2 + grid.radius
            self.rects.append((x-dx, y-dy, x+dx, y+dy))
            for sx in (-1, 1):
                for sy in (-1, 1):
                    p = x+sx*(dx+.075), y+sy*(dy+.075)
                    if grid.free(*p):
                        corners.append(p)
        self.edges = {a: [] for a in corners}
        for i, a in enumerate(corners):
            for b in corners[i+1:]:
                if self.clear(a, b):
                    self.edges[a].append(b)
                    self.edges[b].append(a)

    def clear(self, a, b):
        return not any(intersects(a, b, r) for r in self.rects)

    def route(self, start, goal, peers=(), closures=(), *, docking=True):
        start, dock = tuple(start[:2]), tuple(goal[:2])
        target = (dock[0]-.35, dock[1]) if docking else dock
        # Other bases occupy their current positions, even while servicing a shelf.
        fixed = [(x-1.09, y-1.09, x+1.09, y+1.09) for x, y in peers]
        fixed.extend(closures)

        def available(a, b):
            return not any(intersects(a, b, r) for r in fixed)

        if not all(self.grid.free(*pt) for pt in (start, target, dock)):
            raise RuntimeError('起点或停靠点不可通行')
        if not available(start, start):
            raise RuntimeError('当前位置在封锁区域内')
        if not self.clear(target, dock) or not available(target, dock):
            raise RuntimeError('停靠位被占用')
        if math.dist(start, dock) < .04 and available(start, dock):
            return [list(start), list(dock)]
        extra = [(x, y) for x0, y0, x1, y1 in fixed
                 for x in (x0-.05, x1+.05) for y in (y0-.05, y1+.05)
                 if self.grid.free(x, y)]
        opened = [(math.dist(start, target), 0., start)]
        cost, parent = {start: 0.}, {}
        while opened:
            _, g, a = heapq.heappop(opened)
            if g > cost[a]:
                continue
            if a == target:
                path = [list(dock), list(target)] if docking else [list(dock)]
                while a != start:
                    a = parent[a]
                    path.append(list(a))
                return path[::-1]
            static = self.edges.get(a)
            others = static if static is not None else [b for b in self.edges if self.clear(a, b)]
            for b in others + [p for p in [target, *extra] if self.clear(a, p)]:
                new = g + math.dist(a, b)
                if new + 1e-8 >= cost.get(b, math.inf) or not available(a, b):
                    continue
                parent[b], cost[b] = a, new
                heapq.heappush(opened, (new+math.dist(b, target), new, b))
        raise RuntimeError('找不到通往停靠位的无碰路线')


def estimate(path, yaw=0.):
    """Travel seconds with turning and intermediate braking (ending faces east)."""
    seconds = 0.
    for a, b in zip(path, path[1:]):
        if math.dist(a, b) < .001:
            continue
        angle = math.atan2(b[1]-a[1], b[0]-a[0])
        seconds += abs(math.remainder(angle-yaw, 2*math.pi))/.65
        seconds += math.dist(a, b)/.30 + 1.4
        yaw = angle
    return seconds + abs(yaw)/.65
