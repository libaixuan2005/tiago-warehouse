import math

import pytest

from warehouse_planning.routes import estimate, intersects, Roadmap


class Floor:
    rectangles = [(0, 0, 1., 1.)]
    radius = .4

    def free(self, x, y):
        return max(abs(x), abs(y)) > .9


def test_intersections():
    rect = (-1, -1, 1, 1)
    assert intersects((-2, -2), (2, 2), rect)
    assert intersects((-2, 1), (2, 1), rect)
    assert intersects((1, 1), (1, 1), rect)
    assert not intersects((-2, 1.01), (2, 1.01), rect)
    assert not intersects((-2, 0), (-1.2, 0), rect)


def test_corner_clearance_and_docking():
    road = Roadmap(Floor())
    route = road.route((-4, 0), (4, 0))
    assert route[-2:] == [[3.65, 0], [4, 0]]
    assert len(route) >= 4
    assert all(road.clear(a, b) for a, b in zip(route, route[1:]))
    assert estimate(route) > 8/.3


def test_peer_forces_detour():
    road = Roadmap(Floor())
    direct = road.route((-4, 3), (4, 3))
    detour = road.route((-4, 3), (4, 3), [(0, 3)])
    assert estimate(detour) > estimate(direct)
    assert all(not intersects(a, b, (-1.09, 1.91, 1.09, 4.09))
               for a, b in zip(detour, detour[1:]))
    with pytest.raises(RuntimeError):
        road.route((-4, 3), (4, 3), [(4, 3)])


def test_already_there_and_turn_cost():
    road = Roadmap(Floor())
    goal = [3, 3]
    path = road.route(goal, goal)
    assert path == [goal, goal]
    assert estimate(path) == 0
    assert estimate([[0, 0], [1, 0]], math.pi) > estimate([[0, 0], [1, 0]])
