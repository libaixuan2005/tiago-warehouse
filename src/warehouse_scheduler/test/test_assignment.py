from itertools import permutations
import math
from random import Random

import pytest
from warehouse_scheduler.assignment import dispatch, inspect_plan


def test_tours_match_exhaustive_search():
    rng = Random(2026)
    robots, shelves = ['r1', 'r2', 'r3'], list('12345')
    costs = {(a, b): rng.randint(1, 10) for a in robots+shelves for b in shelves if a != b}

    def duration(robot, itinerary):
        return sum(costs[a, b]+6 for a, b in zip((robot,)+itinerary, itinerary))

    routes, end = inspect_plan(robots, shelves, costs)
    best = min(max(duration('r1', t[:i]), duration('r2', t[i:j]), duration('r3', t[j:]))
               for t in permutations(shelves) for i in range(6) for j in range(i, 6))
    assert sorted(s for route in routes.values() for s in route) == shelves
    assert end == best == max(duration(r, path) for r, path in routes.items())


def test_inspection_depends_on_positions():
    for closest in ['a', 'b']:
        travel = {(r, '1'): 1 if r == closest else 10 for r in ['a', 'b']}
        routes, _ = inspect_plan(['a', 'b'], ['1'], travel)
        assert routes[closest] == ('1',)


def test_dispatch_uses_both_legs():
    costs = {('r1', 'x'): 1, ('r1', 'y'): 4, ('r2', 'x'): 2, ('r2', 'y'): 3,
             ('x', 'A'): 10, ('y', 'A'): 2, ('x', 'B'): 3, ('y', 'B'): 4}
    orders, end = dispatch(['r1', 'r2'], ['x', 'y'], ['A'], costs)
    assert orders == {'r2': ('y', 'A')} and end == 5
    orders, end = dispatch(['r1', 'r2'], ['x', 'y'], ['A', 'B'], costs)
    assert orders == {'r1': ('x', 'B'), 'r2': ('y', 'A')} and end == 5
    assert dispatch(['r1', 'r2'], ['x'], ['A'], costs)[0] == {'r1': ('x', 'A')}


def test_invalid_requests():
    with pytest.raises(ValueError):
        dispatch(['r1', 'r2'], ['x', 'y'], ['A', 'A'], {})
    with pytest.raises(ValueError):
        dispatch(['r1', 'r2'], ['x'], ['A', 'B'], {})
    with pytest.raises(RuntimeError):
        inspect_plan(['r1'], ['x'], {('r1', 'x'): math.inf})
