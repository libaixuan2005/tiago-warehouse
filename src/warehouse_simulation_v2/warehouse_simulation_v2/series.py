"""Repeated dispatch over a single observed inventory. Only completed cartons can leave."""
from concurrent.futures import ThreadPoolExecutor
from itertools import permutations
import math
from queue import Empty
import threading
import time
from gazebo_msgs.srv import GetEntityState
from std_srvs.srv import Trigger
from warehouse_scheduler.assignment import dispatch
from .fulfillment import execute


def allocate(crew, stock, zones, costs, sources=()):
    if not sources:
        return dispatch(crew, stock, zones, costs)
    if (len(sources) != len(zones) or len(set(sources)) != len(zones)
            or not set(sources) <= set(stock) or len(crew) < len(zones)):
        raise ValueError('指定货架缺货、重复或数量不匹配')
    def score(team):
        legs = [costs[r,s]+costs[s,z] for r,s,z in zip(team,sources,zones)]
        return max(legs), sum(legs), team
    end, _, team = min(map(score, permutations(sorted(crew), len(zones))))
    if not math.isfinite(end):
        raise RuntimeError('指定订单不可达')
    return dict(zip(team,zip(sources,zones))), end


def call(fleet, service, topic, request):
    client = fleet.create_client(service, topic)
    try:
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('仿真服务不可用 '+topic)
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(5) or not future.result().success:
            raise RuntimeError('服务执行失败 '+topic)
        return future.result()
    finally:
        fleet.destroy_client(client)


def outbound(fleet, zone, shipment):
    if shipment['phase'] != 'DELIVERED' or shipment['receipt']['station'] != zone:
        raise RuntimeError('禁止清空未验收的台位')
    name = 'stock_'+shipment['order'][0]
    previous, size = fleet.released_items[name]
    slot = fleet.lanes.get(zone,0)
    goal = [-6.08,previous[1]+(slot-3.5)*.09,.78]
    call(fleet,Trigger,'/warehouse_sim/outfeed/'+zone,Trigger.Request())
    stable = 0
    deadline = time.monotonic()+18
    while time.monotonic()<deadline:
        time.sleep(.25)
        response = call(fleet,GetEntityState,'/warehouse_sim/get_entity_state',
                        GetEntityState.Request(name=name,reference_frame='world'))
        p = response.state.pose.position
        actual = [p.x,p.y,p.z]
        # The carton may settle on its side. Require a full footprint on the
        # back of the table, clear of the next drop, for three successive samples.
        velocity = response.state.twist.linear
        stored = (abs(p.x-goal[0])<.05 and abs(p.y-goal[1])<.045
                  and abs(p.y-previous[1])<.36 and .765<p.z<.805
                  and math.hypot(velocity.x,velocity.y,velocity.z)<.012)
        stable = stable+1 if stored else 0
        if stable>=3:
            fleet.released_items[name]=(actual,size)
            fleet.lanes[zone]=slot+1
            fleet.record('OUTBOUND', station=zone, model=name,position=actual,slot=slot)
            return
    raise RuntimeError('下游输送未确认，停止重复派单 '+name)


def run_series(fleet, results):
    fleet.lanes = {}
    crew = list(fleet.robots)
    pending = [(f'order-{i+1}',z) for i,z in enumerate(fleet.zones)]
    ids = {i for i,_ in pending}
    taken = {}
    inbox = fleet.inbox
    stock = lambda: [s for s,row in fleet.inventory.items() if row['state']=='available']
    if len(stock()) < len(pending):
        raise RuntimeError('盘点确认的库存不足')
    if fleet.sources and (len(fleet.sources)!=len(pending) or not set(fleet.sources)<=set(stock())
                          or len(set(fleet.sources))!=len(pending)):
        raise ValueError('逐单来源必须是已确认且互不重复的有货货架')
    if inbox:
        with inbox.lock:
            inbox.open = True
    wave = 0
    pins = {key:s for (key,_),s in zip(pending,fleet.sources)}
    try:
        while True:
            if inbox:
                while True:
                    try:
                        _, req = inbox.queue.get_nowait()
                    except Empty:
                        break
                    key = req.get('id') if isinstance(req,dict) else None
                    zone = req.get('zone') if isinstance(req,dict) else None
                    if (not isinstance(key,str) or not key.strip() or key in ids or
                            zone not in ('A','B','C') or len(stock())<=len(pending)):
                        fleet.record('ORDER_REJECTED', reason='编号、台位无效或库存不足')
                        continue
                    pending.append((key,zone))
                    ids.add(key)
                    fleet.record('QUEUED', order_id=key, zone=zone)
            if not pending:
                if not inbox or inbox.close_if_empty():
                    break
                continue
            wave += 1
            zones = []
            for key,z in pending[:min(fleet.width or len(crew),len(crew))]:
                if z in zones or (zones and ((key in pins)!=(pending[0][0] in pins))):
                    break
                zones.append(z)
            for z in zones:
                if z in taken:
                    outbound(fleet,z,taken.pop(z))
            costs = fleet.costs()
            sources = [pins[k] for k,_ in pending[:len(zones)] if k in pins]
            batch, duration = allocate(crew,stock(),zones,costs,sources)
            inject = fleet.withdraw if wave==1 else ''
            robot = (fleet.offer_orders(batch,inject)
                     if inject or getattr(fleet,'offer_seconds',0) else None)
            if robot:
                if robot not in batch or len(crew)<2:
                    raise ValueError('退出测试需要一台已派单车辆和接替车辆')
                crew.remove(robot)
                source,zone = batch[robot]
                fleet.record('ROBOT_UNAVAILABLE', robot=robot, station=zone, shelf=source)
                # Pin the original shelf and destination. A withdrawn vehicle stays parked.
                if len(zones)>len(crew):
                    pairs = [batch[robot]]+[o for r,o in batch.items() if r!=robot]
                    keys = {z:i for i,z in pending[:len(zones)]}
                    pending[:len(zones)] = [(keys[z],z) for _,z in pairs]
                    pins.update({keys[z]:s for s,z in pairs})
                    zones = [z for _,z in pairs][:len(crew)]
                    sources = [s for s,_ in pairs][:len(crew)]
                else:
                    sources = [next(s for s,d in batch.values() if d==z) for z in zones]
                batch,duration = allocate(crew,stock(),zones,costs,sources)
                successor = next(r for r,o in batch.items() if o==(source,zone))
                fleet.record('HANDOFF', robot=robot, successor=successor, shelf=source, station=zone)
            # A parked peer may occupy the next shelf or receiving dock. Give it
            # its own reserved route away from the station before dispatching.
            with fleet.traffic.condition:
                clear = [r for r in crew if r not in batch and any(
                    math.dist(fleet.traffic.poses[r][0],fleet.world.goals[stop][:2])<1.09
                    for order in batch.values() for stop in order)]
            if clear:
                fleet.go_home(clear)
            keys = {z:i for i,z in pending[:len(zones)]}
            fleet.record('ASSIGNED', orders=batch, order_ids=keys, wave=wave,
                         travel_estimate_sim_s=duration)
            for robot,(s,z) in batch.items():
                fleet.update_stock(s,state='reserved',carrier=robot,destination=z)
            with ThreadPoolExecutor(max_workers=len(batch)) as pool:
                tasks = {r:pool.submit(execute,fleet,r,o) for r,o in batch.items()}
                for r,task in tasks.items():
                    row = task.result()
                    row.update(robot=r,wave=wave)
                    zone = row['order'][1]
                    results[keys[zone]]=row
                    if row['phase']!='DELIVERED':
                        raise RuntimeError('配送未通过验收，停止后续派单')
                    taken[zone]=row
            del pending[:len(zones)]
            fleet.record('WAVE_DONE',wave=wave,completed=len(results))
    finally:
        if inbox:
            with inbox.lock:
                inbox.open=False
