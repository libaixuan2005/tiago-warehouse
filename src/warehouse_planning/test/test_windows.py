import math

import pytest

from warehouse_planning.windows import (CRUISE, HEADWAY, Slot, capsule, eta,
                                        occupancy, route_key, schedule, stop_reason)


def test_caps_and_finite_segments():
    assert capsule((-2, 0), (2, 0), (0, 1), (0, -1), 1) == (1., 3.)
    assert capsule((0, 0), (0, 0), (-2, 0), (2, 0), .1) == (0., 0.)
    assert capsule((2, 0), (4, 0), (0, 0), (1, 0), .5) is None
    assert capsule((-2, 1), (2, 1), (0, 0), (0, 0), 1) == (2., 2.)
    assert capsule((-2, 0), (2, 0), (-1, 0), (1, 0), .5) == (.5, 3.5)


def test_repeated_pass_is_conservative():
    assert occupancy([(-4, 0), (4, 0), (-4, 0)], [(0, 0)], 1.) == (3., 13.)
    assert occupancy([(0, 0)], [(0, 1.5)]) is None
    assert eta([(0, 0), (1, 0), (1, 1)], 0., 1.5) > 1.5/CRUISE + 1.4


def test_earliest_departure_and_late_leader():
    east = [(-4, 0), (4, 0)]
    north = [(0, -4), (0, 4)]
    first = Slot('east', 7., {})
    second, windows, blockers = schedule(north, math.pi/2, 5., [('a', east, 0., first)])
    assert not blockers
    assert second.launch == pytest.approx(7. + 2*1.08/CRUISE + HEADWAY)
    assert windows[0]['entry_s'] == pytest.approx(windows[0]['leader_exit_s'] + HEADWAY)
    assert stop_reason(second, 7., north, {}) == 'window'
    near = [(0, -1.4), (0, 4)]
    assert stop_reason(second, 99., near, {'a': (first, east)}) == 'occupied:a'
    # A receding leader still occupies the crossing until its center clears 1.08 m.
    assert stop_reason(second, 99., near, {'a': (first, [(.9, 0), (4, 0)])}) == 'occupied:a'
    assert not stop_reason(second, 99., near, {'a': (first, [(2, 0), (4, 0)])})
    assert not stop_reason(second, 99., near, {'a': (Slot('new', 0., {}), east)})
    assert second.key == route_key(north)


def test_shared_destination_and_stationary_peer_block():
    for path, slot in [([(1, 0)], None), ([(1, 4), (1, 0)], Slot('busy', 0., {}))]:
        assert schedule([(-4, 0), (4, 0)], 0., 1., [('r', path, 0., slot)])[2] == ['r']


def test_multiple_leaders_and_independent_vehicle():
    peers = [('a', [(0, -4), (0, 4)], math.pi/2, Slot('a', 0., {})),
             ('b', [(2, -3), (2, 4)], math.pi/2, Slot('b', 24., {})),
             ('c', [(6, 3)], 0., None)]
    slot, windows, blockers = schedule([(-5, 0), (5, 0)], 0., 0., peers)
    assert not blockers and set(slot.leaders) == {'a', 'b'}
    assert all(w['entry_s'] >= w['leader_exit_s'] + HEADWAY - 1e-8 for w in windows)
