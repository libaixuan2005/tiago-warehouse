from concurrent.futures import ThreadPoolExecutor
import math
from threading import Event
from types import SimpleNamespace

from warehouse_simulation_v2.traffic import Traffic


def test_crossing_waits_until_conflict_clears():
    class Straight:
        @staticmethod
        def route(start, goal, peers):
            return [start, goal]

    world = SimpleNamespace(roadmap=Straight(), goals={'north': [0, 3], 'east': [3, 0]})
    waiting = Event()
    events = []

    def record(phase, **fields):
        events.append((phase, fields['robot']))
        if phase == 'TRAFFIC_WAIT':
            waiting.set()

    t = Traffic(world, ['a', 'b'], record)
    t.update('a', [0, -3])
    t.update('b', [-3, 0])
    t.reserve('a', 'north', timeout=1)
    with ThreadPoolExecutor(max_workers=1) as pool:
        b = pool.submit(t.reserve, 'b', 'east', 2)
        assert waiting.wait(1)
        assert not b.done() and 'b' not in t.active
        # The first robot has crossed but has not reached its destination.
        t.update('a', [0, 1.5])
        assert b.result(timeout=1) == [[-3, 0], [3, 0]]
        assert 'a' in t.active
    assert events == [('RESERVED', 'a'), ('TRAFFIC_WAIT', 'b'), ('RESERVED', 'b')]


def timed_crossing():
    world = SimpleNamespace(
        roadmap=SimpleNamespace(route=lambda start, goal, peers: [start, goal]),
        goals={'north': [0, 4], 'east': [4, 0]})
    now = [10.]
    traffic = Traffic(world, ['a', 'b'], lambda *args, **kw: None,
                      timed=True, clock=lambda: now[0], headings={'b': math.pi/2})
    traffic.update('a', [-4, 0])
    traffic.update('b', [0, -4])
    traffic.reserve('a', 'east', timeout=1)
    traffic.reserve('b', 'north', timeout=1)
    return traffic, now


def test_timed_crossing_waits_again_until_leader_clears_original_corridor():
    traffic, now = timed_crossing()
    key = traffic.slots['b'].key
    assert traffic.passes()['b'] == [key, 'window']
    now[0] = traffic.slots['b'].launch
    assert traffic.passes()['b'] == [key, '']
    traffic.update('b', [0, -1.4])
    traffic.update('a', [.9, 0])
    assert traffic.passes()['b'] == [key, 'occupied:a']
    traffic.update('a', [1.6, 0])
    assert traffic.passes()['b'] == [key, '']
    traffic.arrived('a')
    assert 'a' not in traffic.passes() and 'a' not in traffic.slots


def test_timed_grants_stop_on_stale_data_pause_and_cancellation():
    traffic, now = timed_crossing()
    now[0] = traffic.slots['b'].launch
    assert traffic.passes('a')['a'][1] == 'test_delay'
    traffic.paused = True
    assert not traffic.passes()
    traffic.paused = False
    position, stamp = traffic.poses['a']
    traffic.poses['a'] = (position, stamp-5)
    assert not traffic.passes()
    traffic.update('a', position)
    assert len(traffic.passes()) == 2
    traffic.cancel()
    assert not traffic.passes()
