"""Exact small-fleet min-max partition for inspection, and inventory-aware dispatch."""
from functools import lru_cache
from itertools import permutations
import math


def inspect_plan(robots, shelves, travel, service=6.):
    """Open tours. Held-Karp per start, then partition to minimize last finish."""
    robots, shelves = sorted(robots), sorted(shelves)

    @lru_cache(None)
    def visit(origin, mask):
        if not mask:
            return 0., ()
        options = []
        for i, shelf in enumerate(shelves):
            if mask & (1 << i):
                duration, rest = visit(shelf, mask ^ (1 << i))
                options.append((travel[origin, shelf] + service + duration, (shelf,) + rest))
        return min(options)

    @lru_cache(None)
    def split(i, remaining):
        if i == len(robots):
            return (0., 0., ()) if remaining == 0 else (math.inf, math.inf, ())
        subset = remaining
        best = (math.inf, math.inf, ())
        while True:
            if i < len(robots)-1 or subset == remaining:
                duration, tour = visit(robots[i], subset)
                finish, total, rest = split(i+1, remaining ^ subset)
                best = min(best, (max(duration, finish), duration+total, (tour,)+rest))
            if not subset or i == len(robots)-1:
                break
            subset = (subset-1) & remaining
        return best

    end, _, routes = split(0, (1 << len(shelves))-1)
    if not math.isfinite(end):
        raise RuntimeError('存在不可达货架')
    return dict(zip(robots, routes)), end


def dispatch(robots, available, destinations, costs):
    """Choose distinct source docks and robots by estimated completion time."""
    n = len(destinations)
    if n > len(robots) or n > len(available):
        raise ValueError('没有足够的空闲车辆或已确认库存')
    if n == 0 or len(set(destinations)) != n:
        raise ValueError('需要不同的目的地')
    best = None
    for crew in permutations(sorted(robots), n):
        for sources in permutations(sorted(available), n):
            legs = [costs[r, s] + costs[s, d] for r, s, d in zip(crew, sources, destinations)]
            key = max(legs), sum(legs), crew, sources
            if best is None or key < best:
                best = key
    end, _, crew, sources = best
    if not math.isfinite(end):
        raise RuntimeError('无可达的配送组合')
    return {r: (s, d) for r, s, d in zip(crew, sources, destinations)}, end
