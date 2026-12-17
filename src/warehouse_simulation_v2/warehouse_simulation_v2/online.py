"""Receive live ROS orders while the first deliveries are underway."""
import json
from queue import Empty, Full, Queue
import threading

from warehouse_scheduler.rolling import RollingDispatch


class OrderInbox:
    def __init__(self, fleet):
        self.fleet = fleet
        self.lock = threading.Lock()
        self.open = False
        self.queue = Queue(maxsize=32)

    def receive(self, message):
        try:
            if len(message.data) > 256:
                raise ValueError('消息过长')
            request = json.loads(message.data)
            with self.lock:
                if not self.open:
                    raise ValueError('当前未开放接单')
                self.queue.put_nowait((self.fleet.now(), request))
        except (ValueError, Full) as exc:
            self.fleet.record('ORDER_REJECTED', reason=str(exc) or '队列已满')

    def close_if_empty(self):
        with self.lock:
            if not self.queue.empty():
                return False
            self.open = False
            return True


def process_orders(fleet, jobs, initial, launch):
    """Run on the mission thread so cost estimation never blocks ROS callbacks."""
    inbox = fleet.inbox
    planner = RollingDispatch(fleet.robots, initial)

    def plan(request=None):
        costs = fleet.costs()
        available = [s for s, row in fleet.inventory.items() if row['state'] == 'available']
        return planner.plan(available, costs, fleet.now(), request)

    def release():
        data = plan()
        if data['changes']:
            fleet.record('ORDER_REPLANNED', **data)
        orders = planner.commit(fleet.now())
        launch(orders, data['travel_estimate_sim_s'],
               {z: planner.ids[z] for _, z in orders.values()})

    try:
        while True:
            if fleet.traffic.closed:
                raise RuntimeError('调度已停止')
            if any(f.done() and f.result()['phase'] != 'DELIVERED' for f in jobs.values()):
                raise RuntimeError('配送失败，停止接收新任务')
            if not planner.pending and all(f.done() for f in jobs.values()) and inbox.close_if_empty():
                return
            try:
                stamp, request = inbox.queue.get(timeout=.1)
            except Empty:
                if planner.pending and fleet.now() >= planner.deadline:
                    release()
                continue
            if planner.pending and stamp >= planner.deadline:
                release()
            try:
                planner.validate(request)
                data = plan(request)
            except (ValueError, RuntimeError) as exc:
                key = request.get('id') if isinstance(request, dict) else None
                fleet.record('ORDER_REJECTED', reason=str(exc),
                             order_id=key if isinstance(key, str) else None)
                continue
            fleet.record('ORDER_PLANNED', order_id=request['id'], zone=request['zone'],
                         received_s=stamp, **data)
    finally:
        with inbox.lock:
            inbox.open = False
        fleet.record('ORDERS_CLOSED', order_ids=planner.ids)
