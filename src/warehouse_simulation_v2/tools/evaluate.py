#!/usr/bin/env python3
"""Offline only. Check a completed inventory, and optional deliveries, against the spawn log."""
import argparse
import json
import math
from pathlib import Path


def check_roadblock(root, events):
    """Check against the fixture only after the control processes have stopped."""
    from warehouse_planning.routes import intersects
    truth = json.loads((root/'evaluation/roadblock.json').read_text())
    if not truth['spawned']:
        return dict(passed=False, reason='未生成障碍')
    robot, stage = truth['robot'], truth['stage']
    x, y = truth['center']
    half = truth['size']/2
    rect = (x-half, y-half, x+half, y+half)
    history = [e for e in events if e.get('robot') == robot]
    if stage == 'brief':
        stop = next((e for e in history if e['phase'] == 'LASER_STOP'
                     and e['sim_s'] >= truth['request_s']), None)
        if not stop or not truth.get('removed'):
            return dict(passed=False, reason='未确认短暂停车及撤障')
        trip = [e for e in history if e.get('station') == stop['station']]
        resume = next((e for e in trip if e['phase'] == 'MOVEMENT'
                       and e['sim_s'] > stop['sim_s']), None)
        original = next((e['path'] for e in trip if e['phase'] == 'RESERVED'), [])
        crossed = any(intersects(a, b, rect) for a, b in zip(original, original[1:]))
        arrived = bool(resume and any(e['phase'] == 'AT_SHELF' and e['sim_s'] > resume['sim_s']
                                      for e in trip))
        changed = any(e['phase'] == 'ROAD_BLOCKED' for e in trip)
        return dict(passed=arrived and not changed and crossed, stage=stage,
                    robot=robot, station=stop['station'], arrived=arrived, rerouted=changed,
                    request_to_remove_reply_s=round(truth['removed_s']-truth['request_s'], 2),
                    stop_to_resume_s=round(resume['sim_s']-stop['sim_s'], 2) if resume else None)
    for i, e in enumerate(history):
        if e['phase'] != 'ROAD_BLOCKED' or e['sim_s'] < truth['request_s']:
            continue
        old = e['old_path']
        if not any(intersects(a, b, rect) for a, b in zip(old, old[1:])):
            continue
        grant = next((g for g in history[i+1:] if g['phase'] == 'RESERVED'
                      and g.get('ticket') == e['ticket'] and g['station'] == e['station']), None)
        if grant is None:
            continue
        path = grant['path']
        clear = all(not intersects(a, b, rect) and not intersects(a, b, e['forbidden'])
                    for a, b in zip(path, path[1:]))
        points = [json.loads(line) for line in (root/'mission/poses.jsonl').read_text().splitlines()]
        samples = [(t, px, py) for t, r, px, py, _ in points
                   if r == robot and t >= truth['request_s']]
        nearest = min((math.hypot(max(0., abs(px-x)-half), max(0., abs(py-y)-half))
                       for t, px, py in samples), default=0.)
        arrived = any(t >= grant['sim_s'] and math.dist((px, py), truth['goal']) < .06
                      for t, px, py in samples)
        cargo = (any(row['phase'] == 'CARRY' and row['sim_s'] <= truth['request_s']
                     for row in history[:i]) and
                 any(row['phase'] == 'DELIVERED' and row['station'] == e['station']
                     for row in history[i+1:]))
        ok = (clear and arrived and nearest > .35 and math.dist(path[-1], truth['goal']) < .01
              and (stage != 'carry' or cargo))
        return dict(passed=ok, robot=robot, stage=stage, station=e['station'],
                    observed_scans=e['scans'], old_intersects=True, new_clear=clear,
                    arrived=arrived, cargo_delivered=cargo if stage == 'carry' else None,
                    min_sampled_center_to_box_m=round(nearest, 3),
                    spawn_request_to_grant_s=round(grant['sim_s']-truth['request_s'], 3),
                    detection_to_grant_s=round(grant['sim_s']-e['sim_s'], 3))
    return dict(passed=False, reason='缺少与实物相交的旧路径或对应的新预约')


def validate_dispatch(summary, events):
    """Check the complete stream, including provisional orders superseded before release."""
    audit_done = False
    assignments, accepted, ids, provisional = {}, {}, {}, {}
    batches = changes = rejected = 0
    valid = True
    for event in events:
        phase = event['phase']
        if phase == 'AUDIT_DONE':
            audit_done = True
        elif phase == 'ORDER_REJECTED':
            rejected += 1
        elif phase in ('ORDER_PLANNED', 'ORDER_REPLANNED'):
            valid &= bool(summary.get('online') and batches)
            if phase == 'ORDER_PLANNED':
                zone, key = event['zone'], event['order_id']
                valid &= zone not in accepted and key not in accepted.values()
                accepted[zone] = key
            new = {z: [r, s] for r, (s, z) in event['orders'].items()}
            diff = {z: dict(before=v, after=new.get(z)) for z, v in provisional.items()
                    if v != new.get(z)}
            changes += len(diff)
            valid &= (diff == event['changes'] and set(new) == accepted.keys()-ids.keys()
                      and len(new) == len(event['orders'])
                      and not assignments.keys() & event['orders'].keys())
            provisional = new
        elif phase == 'ASSIGNED':
            valid &= audit_done and not assignments.keys() & event['orders'].keys()
            assignments.update(event['orders'])
            batch = {z: [r, s] for r, (s, z) in event['orders'].items()}
            keys = event.get('order_ids', {z: 'initial-'+z for z in batch})
            if batches == 0:
                valid &= set(batch) == set(summary.get('initial_zones', batch))
                accepted.update(keys)
            else:
                valid &= batch == provisional
                provisional = {}
            valid &= (set(keys) == set(batch) and not ids.keys() & keys.keys()
                      and all(accepted.get(z) == key for z, key in keys.items()))
            ids.update(keys)
            batches += 1
        elif phase in ('PICK', 'CARRY', 'PLACE', 'DELIVERED'):
            robot = event['robot']
            valid &= robot in assignments
            if robot in assignments:
                s, z = assignments[robot]
                valid &= event.get('shelf', s) == s and event.get('station', z) == z
    valid &= (bool(batches) and not provisional and accepted == ids
              and assignments == {r: d['order'] for r, d in summary['deliveries'].items()})
    return dict(passed=valid, batches=batches, order_ids=ids,
                reassignments=changes, rejected=rejected)


def verify_series(summary, events):
    expected = {f'order-{i+1}':z for i,z in enumerate(summary['initial_zones'])}
    rows = summary['deliveries']
    waves, done, busy, occupied, handed = 0, set(), {}, {}, []
    valid = False
    phases = ['BOX_LOCATED','PICK','PAYLOAD_ATTACHED','CARRY','PLACE','DELIVERED']
    for e in events:
        p, r = e['phase'], e.get('robot')
        if p == 'AUDIT_DONE':
            valid = True
        elif p == 'QUEUED':
            valid &= e['order_id'] not in expected and summary['online']
            expected[e['order_id']] = e['zone']
        elif p == 'OUTBOUND':
            valid &= occupied.pop(e['station'], None) == e['model']
        elif p == 'HANDOFF':
            handed.append(e)
        elif p == 'ASSIGNED':
            waves += 1
            valid &= not busy and waves==e['wave']
            for name,(s,z) in e['orders'].items():
                key = e['order_ids'][z]
                valid &= (key not in done and z not in occupied and name in summary['robots']
                          and expected.get(key)==z and key in rows and rows[key]['robot']==name
                          and rows[key]['order']==[s,z] and rows[key]['wave']==waves)
                busy[name] = [key,s,z,[]]
        elif p in phases:
            if r not in busy:
                valid = False
                continue
            key,s,z,actual = busy[r]
            actual.append(p)
            if p=='PAYLOAD_ATTACHED':
                valid &= e['grasped_model']=='stock_'+s
            if p=='PICK':
                valid &= e['shelf']==s
            if p in ('PLACE','DELIVERED'):
                valid &= e['station']==z
            if p=='DELIVERED':
                valid &= (actual==phases and e['lift_m']>=.05 and e['error_m']<.08
                          and z not in occupied and rows.get(key,{}).get('phase')=='DELIVERED')
                occupied[z]='stock_'+s
                done.add(key)
                del busy[r]
    valid &= bool(waves) and not busy and done==set(expected)==set(rows)
    if summary.get('sources'):
        valid &= all(rows.get(f'order-{i+1}',{}).get('order',[None])[0]==source
                     for i,source in enumerate(summary['sources']))
    for e in handed:
        valid &= e['robot']!=e['successor'] and any(
            row['robot']==e['successor'] and row['order']==[e['shelf'],e['station']]
            for row in rows.values())
    return dict(passed=valid,batches=waves,reassignments=len(handed),order_ids=sorted(done))


def verify_return(summary, events):
    from warehouse_simulation_v2.scene import STARTS
    parked = {e['robot']:e for e in events if e['phase']=='PARKED'}
    return (set(parked)==set(summary['robots']) and
            all(math.dist(e['position'],STARTS[r][:2])<=.07 for r,e in parked.items()))


def verify_link(events,poses):
    drops = [e for e in events if e['phase']=='POSE_DROP_START']
    ends = [e for e in events if e['phase']=='POSE_DROP_END']
    if not drops or not ends:
        return dict(passed=False,reason='未完整触发中断')
    start, end = drops[0]['sim_s'],ends[0]['sim_s']
    pause = next((e['sim_s'] for e in events if e['phase']=='MOTION_PAUSED'
                  and start<=e['sim_s']<end),None)
    resumed = next((e['sim_s'] for e in events if e['phase']=='MOTION_PERMITTED'
                    and e['sim_s']>=end),None)
    motion = {}
    for robot in ['robot1','robot3']:
        xy=[(x,y) for t,r,x,y,_ in poses if r==robot and start+1.5<=t<end]
        if len(xy)>2:
            motion[robot]=round(max(math.dist(xy[0],p) for p in xy),4)
    return dict(passed=bool(pause and resumed and len(motion)==2 and max(motion.values())<.05
                            and any(e['phase']=='MOVEMENT' and e['sim_s']>=end for e in events)),
                pause_after_s=round(pause-start,2) if pause else None,
                resumed_after_s=round(resumed-end,2) if resumed else None,
                observed_drift_m=motion)


def evaluate(root):
    truth = json.loads((root/'evaluation/spawn.json').read_text())
    summary = json.loads((root/'mission/summary.json').read_text())
    audit = json.loads((root/'mission/audit.json').read_text())
    events = [json.loads(line) for line in (root/'mission/events.jsonl').read_text().splitlines()]
    stock, rows = truth['stock'], audit['shelves']
    expected = set(stock)
    observed = {s for s, v in rows.items() if v['state'] == 'available'}
    shelves = {f'shelf{i}' for i in range(1, 10)}
    empty = {s for s, v in rows.items() if v['state'] == 'empty'}
    unresolved = shelves - empty - observed
    visits = [s for route in audit['plan'].values() for s in route]
    observations = {row['station']: row for row in events if row['phase'] == 'OBSERVED'}
    partial = summary.get('recalled',False) and summary['mode']=='patrol'
    evidence = all(s in observations and observations[s]['state'] == row['state']
                   and s in audit['plan'].get(observations[s]['robot'], []) for s, row in rows.items() if not partial or row['state']!='unknown')
    errors = {s: round(1000*math.dist(rows[s]['position'][:2], (stock[s]['x'], stock[s]['y'])), 2)
              for s in sorted(expected & observed)}
    contacts = summary.get('contacts') or {}
    safe = all(contacts.get(k) == 0 for k in ('robot_collision_events',
                                                'static_obstacle_collision_events'))
    deliveries = summary.get('deliveries', {})
    delivered = [d['order'] for d in deliveries.values() if d['phase'] == 'DELIVERED']
    valid_orders = (len(set(s for s, _ in delivered)) == len(delivered)
                    and len(set(d for _, d in delivered)) == len(delivered)
                    and all(s in observed for s, _ in delivered))
    dispatch = None
    if summary['mode']=='deliver' and summary.get('series'):
        dispatch = verify_series(summary, events)
        valid_orders = (dispatch['passed'] and len({s for s,z in delivered})==len(deliveries)
                        and all(s in observed for s,z in delivered))
    elif summary['mode'] == 'deliver':
        dispatch = validate_dispatch(summary, events)
        valid_orders &= (bool(delivered) and len(delivered) == len(deliveries)
                         and dispatch['passed'])
        for robot, item in deliveries.items():
            receipt = item.get('receipt', {})
            history = [e for e in events if e.get('robot') == robot]
            stages = ('BOX_LOCATED', 'PICK', 'PAYLOAD_ATTACHED', 'CARRY', 'PLACE', 'DELIVERED')
            valid_orders &= (receipt.get('station') == item['order'][1]
                             and [e['phase'] for e in history if e['phase'] in stages] == list(stages)
                             and any(e['phase'] == 'PAYLOAD_ATTACHED' and
                                     e.get('grasped_model') == 'stock_'+item['order'][0]
                                     for e in history))
    ok = (summary['success'] and safe and evidence and valid_orders and sorted(visits) == sorted(shelves)
          and not unresolved and observed == expected and empty == shelves-expected)
    if partial:
        checked = observed | empty
        ok = (summary['success'] and safe and evidence and bool(checked)
              and observed==expected & checked and empty==checked-expected)
    if summary['mode']=='patrol':
        reports = {e['station']:e for e in events if e['phase']=='REPORTED' and e['category']=='box'}
        ok &= (set(reports)==observed and all(e['frame']=='course_map' and e['stamp']>0
               and e['position']==rows[s]['position'] for s,e in reports.items()))
    if summary.get('return_home'):
        ok &= verify_return(summary,events)
    link = None
    if summary.get('fault_start',-1)>=0:
        poses = [json.loads(l) for l in (root/'mission/poses.jsonl').read_text().splitlines()]
        link = verify_link(events,poses)
        ok &= link['passed']
    obstacle = None
    if (root/'evaluation/roadblock.json').is_file():
        obstacle = check_roadblock(root, events)
        ok = ok and obstacle['passed']
    return dict(passed=ok, seed=truth['seed'], mode=summary['mode'], roadblock=obstacle,
                expected=sorted(expected), detected=sorted(observed), empty=sorted(empty),
                missed=sorted(expected-observed), unexpected=sorted(observed-expected),
                unresolved=sorted(unresolved), observations_match=evidence,
                spawn_xy_error_mm=errors, contacts=contacts,
                audit_sim_s=round(audit['sim_s'], 2), total_sim_s=round(summary['duration_sim_s'], 2),
                delivered=delivered, dispatch=dispatch, link=link, partial=partial)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='日志目录，包含 mission 和 evaluation')
    root = parser.parse_args().run.resolve()
    report = evaluate(root)
    output = json.dumps(report, indent=2, ensure_ascii=False)
    (root/'evaluation/metrics.json').write_text(output+'\n')
    print(output)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
