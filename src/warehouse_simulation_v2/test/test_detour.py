from types import SimpleNamespace
from warehouse_planning.routes import Roadmap, intersects
from warehouse_planning.windows import route_key
from warehouse_simulation_v2.traffic import Traffic


def make(timed=False):
    grid = SimpleNamespace(radius=.43, rectangles=[], free=lambda x, y: True)
    world = SimpleNamespace(roadmap=Roadmap(grid), planner=grid,
                            goals={'A': [4, 0], 'B': [5, 0]})
    traffic = Traffic(world, ['a', 'b'], lambda *args, **kwargs: None, timed=timed)
    traffic.update('a', [-4, 0])
    traffic.update('b', [-5, 4])
    traffic.reserve('a', 'A', timeout=.2)
    traffic.update('a', [-2, 0])
    return traffic


def test_timed_detour_revokes_original_lease_before_new_route():
    t = make(timed=True)
    original = t.passes()['a'][0]
    assert t.hold('a', 'A', 1, [-.25, -.25, -.25, .25], 9)
    assert 'a' not in t.passes()
    t.update('b', [4., 0.])
    assert t.reroute('a') is None and 'a' not in t.passes()
    t.update('b', [4., 3.])
    grant = t.reroute('a')
    key = route_key(grant['path'])
    assert key != original and t.passes()['a'] == [key, '']


def test_stop_alternative_then_shared_closure():
    t = make()
    assert t.hold('a', 'A', 1, [-.25, -.25, -.25, .25], 9)
    assert t.active['a'] == [(-2, 0)]
    grant = t.reroute('a')
    assert grant['ticket'] == 1
    path = grant['path']
    assert path[0] == [-2, 0] and path[-1] == [4, 0]
    assert len(path) > 3
    assert t.reroute('a') is None
    assert not t.hold('a', 'A', 1, [-.25, -.25, -.25, .25], 9)
    t.arrived('a')
    t.update('a', [4, 5])
    t.update('b', [-4, 0])
    path = t.reserve('b', 'B', timeout=.2)
    assert all(not intersects(a, b, t.closures[0]) for a, b in zip(path, path[1:]))


def test_no_permit_when_detour_occupied():
    t = make()
    assert not t.hold('a', 'B', 1, [-.25, -.25, -.25, .25], 9)
    assert not t.hold('a', 'A', 1, [4., 0, 4., .25], 9)
    assert t.hold('a', 'A', 1, [-.25, -.25, -.25, .25], 9)
    t.update('b', [4., 0.])
    assert t.reroute('a') is None
    assert t.active['a'] == [(-2, 0)]
    t.update('b', [4., 3.])
    assert t.reroute('a') is not None


def test_no_detour_through_closed_goal():
    t = make()
    t.update('a', [2., 0.])
    assert t.hold('a', 'A', 3, [3.6, -.2, 3.6, .2], 12)
    assert t.reroute('a') is None
    assert t.active['a'] == [(2., 0.)]
