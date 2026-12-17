from concurrent.futures import Future
from types import SimpleNamespace
import json

from warehouse_simulation_v2.online import OrderInbox, process_orders


class FakeFleet:
    def __init__(self):
        self.events = []
        self.robots = ['r1', 'r2', 'r3']
        self.inventory = dict(x=dict(state='available'), y=dict(state='available'),
                              z=dict(state='in_transit'), w=dict(state='empty'))
        self.traffic = SimpleNamespace(closed=False)
        self.inbox = OrderInbox(self)
        self.time = 0.

    def now(self):
        return self.time

    def record(self, phase, **data):
        self.events.append(dict(phase=phase, **data))

    def costs(self):
        return {('r1', 'x'): 1, ('r1', 'y'): 2, ('r2', 'x'): 3, ('r2', 'y'): 15,
                ('x', 'A'): 1, ('y', 'A'): 10, ('x', 'C'): 10, ('y', 'C'): 2}

    def submit(self, key, zone):
        self.inbox.receive(SimpleNamespace(data=json.dumps(dict(id=key, zone=zone))))


def test_inbox_closes_after_last_pending_order_and_discards_duplicate():
    fleet = FakeFleet()
    fleet.submit('too-early', 'A')
    fleet.inbox.open = True
    fleet.inbox.receive(SimpleNamespace(data='invalid'))
    fleet.submit('one', 'A')
    fleet.submit('one', 'A')
    fleet.submit('two', 'C')
    first = Future()
    jobs = {'r3': first}
    launches = []

    def launch(batch, estimate, ids):
        launches.append((batch, ids))
        first.set_result(dict(phase='DELIVERED'))

    # Advance the simulated clock on each refresh, without sleeping for six seconds.
    def tick():
        fleet.time += 2.
        return fleet.time

    fleet.now = tick
    process_orders(fleet, jobs, {'r3': ('z', 'B')}, launch)
    assert launches == [({'r1': ('y', 'C'), 'r2': ('x', 'A')}, {'C': 'two', 'A': 'one'})]
    assert not fleet.inbox.open
    fleet.submit('too-late', 'C')
    assert fleet.inbox.queue.empty()
    assert [e['phase'] for e in fleet.events] == [
        'ORDER_REJECTED', 'ORDER_REJECTED', 'ORDER_PLANNED', 'ORDER_REJECTED',
        'ORDER_PLANNED', 'ORDERS_CLOSED', 'ORDER_REJECTED']
    assert fleet.events[4]['changes']['A']['after'] == ('r2', 'x')
