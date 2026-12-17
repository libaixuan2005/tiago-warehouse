import math

import pytest

from warehouse_scheduler.rolling import RollingDispatch


def setup_case():
    costs = {('r1', 'x'): 1, ('r1', 'y'): 2, ('r2', 'x'): 3, ('r2', 'y'): 15,
             ('x', 'A'): 1, ('y', 'A'): 10, ('x', 'C'): 10, ('y', 'C'): 2}
    planner = RollingDispatch(['r1', 'r2', 'r3'], {'r3': ('z', 'B')})
    return planner, costs


def test_replan_compares_same_two_orders_and_leaves_first_car_alone():
    p, costs = setup_case()
    stock = ['x', 'y', 'z']
    a = p.plan(stock, costs, 5., dict(id='x1', zone='A'))
    assert a['orders'] == {'r1': ('x', 'A')}
    c = p.plan(stock, costs, 7., dict(id='x2', zone='C'))
    assert c['fixed_estimate_sim_s'] == 17
    assert c['travel_estimate_sim_s'] == 4
    assert c['changes'] == {'A': dict(before=('r1', 'x'), after=('r2', 'x'))}
    assert a['deadline_s'] == c['deadline_s'] == 11.
    with pytest.raises(RuntimeError):
        p.commit(10.9)
    assert p.commit(11.) == {'r2': ('x', 'A'), 'r1': ('y', 'C')}
    assert p.committed['r3'] == ('z', 'B')
    assert not p.pending and p.deadline is None


@pytest.mark.parametrize('request_data', [
    None, [], {}, {'id': 'x', 'zone': 'B'}, {'id': 'x', 'zone': 'D'},
    {'id': 'x', 'zone': 'A'}, {'id': 'x1', 'zone': 'C'},
    {'id': 'x', 'zone': None}, {'id': '', 'zone': 'C'},
    {'id': 'x', 'zone': 'C', 'source': 'y'}])
def test_invalid_input_does_not_disturb_the_first_offer(request_data):
    p, costs = setup_case()
    p.plan(['x', 'y'], costs, 0., dict(id='x1', zone='A'))
    with pytest.raises(ValueError):
        p.validate(request_data)
    assert p.pending == {'r1': ('x', 'A')} and p.deadline == 6.


def test_shortage_or_unreachable_order_preserves_state_and_allows_retry():
    p, costs = setup_case()
    p.plan(['x'], costs, 0., dict(id='1', zone='A'))
    new = dict(id='2', zone='C')
    with pytest.raises(ValueError):
        p.plan(['x', 'z'], costs, 1., new)
    blocked = {**costs, ('x', 'C'): math.inf, ('y', 'C'): math.inf}
    with pytest.raises(RuntimeError):
        p.plan(['x', 'y'], blocked, 2., new)
    assert p.pending == {'r1': ('x', 'A')} and 'C' not in p.ids
    assert p.plan(['x', 'y'], costs, 3., new)['deadline_s'] == 6.


def test_cost_refresh_before_release_and_sequential_windows():
    p, costs = setup_case()
    p.plan(['x', 'y'], costs, 0., dict(id='1', zone='A'))
    costs['r1', 'x'] = math.inf
    assert p.plan(['x', 'y'], costs, 6.)['changes']['A']['after'] == ('r2', 'x')
    p.commit(6.)
    p.plan(['x', 'y'], costs, 30., dict(id='2', zone='C'))
    assert p.deadline == 36. and p.pending == {'r1': ('y', 'C')}
