#!/usr/bin/env python3
"""Build one self-contained comparison from the original experiment logs."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from statistics import mean

from crossing import evaluate, rows
from replay import scene


def snapshot(root):
    metrics = evaluate(root)
    if not metrics['passed']:
        raise ValueError(f'Run did not pass validation: {root}')
    events = rows(root/'mission/events.jsonl')
    start = next(e['sim_s'] for e in events if e['phase'] == 'CROSS_START')
    poses = {}
    for t, points in rows(root/'evaluation/positions.jsonl'):
        if 0 <= t-start <= metrics['duration_s']+.001:
            poses[round(t-start, 3)] = [[round(v, 4) for v in points[r]] for r in sorted(points)]
    events = [dict(time=round(e['sim_s']-start, 3), phase=e['phase'],
                   robot=e.get('robot'), reason=e.get('reason'), path=e.get('path'))
              for e in events if e['phase'] in {'SLOT_HOLD', 'SLOT_OPEN', 'RESERVED',
                                                 'DOCKED', 'TRAFFIC_WAIT', 'MOVEMENT'}]
    spawn = json.loads((root/'evaluation/spawn.json').read_text())
    world = (root/'layout/worlds/warehouse_cross.world').read_bytes()
    return dict(metrics=metrics, events=events, docks=scene(root), spawn=spawn,
                frames=list(poses.items()), run=root.name, map_hash=hashlib.sha256(world).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--pair', nargs=2, type=Path, action='append', required=True)
    parser.add_argument('--delay', type=Path, required=True)
    parser.add_argument('--compare', choices=['traffic', 'tracking'], default='traffic')
    args = parser.parse_args()
    tracking = args.compare == 'tracking'
    keys = ('rule', 'mpc') if tracking else ('geometric', 'timed')
    cases = []
    roots = [p.resolve() for pair in args.pair for p in pair] + [args.delay.resolve()]
    if len(set(roots)) != len(roots):
        parser.error('每次重复实验都需要独立的运行日志')
    for left, right in args.pair:
        a, b = snapshot(left), snapshot(right)
        if any(s['metrics']['leader_delay_s'] != 0 for s in (a, b)):
            parser.error('常规组不可包含延误')
        if tracking:
            if (any(s['metrics']['policy'] != 'timed' for s in (a, b))
                    or (a['metrics']['tracking'], b['metrics']['tracking']) != keys):
                parser.error('跟踪对照需要时间窗调度，按 rule、mpc 顺序提供日志')
        elif (a['metrics']['policy'], b['metrics']['policy']) != keys:
            parser.error('每组依次提供几何预约和时间窗预约的无延误日志')
        cases.append([a, b])
    delay = snapshot(args.delay)
    if (delay['metrics']['policy'] != 'timed' or not delay['metrics']['guard']
            or delay['metrics']['tracking'] != cases[0][1]['metrics']['tracking']
            or delay['metrics']['leader_delay_s'] != 12
            or abs(delay['metrics']['wait_s']['robot1']-12) > .21):
        parser.error('延误组需要实测 1 号车暂停 12 秒，且 2 号车触发二次停车')
    reference = cases[0][0]
    for run in [s for pair in cases for s in pair] + [delay]:
        starts = zip(run['frames'][0][1], reference['frames'][0][1])
        if (run['map_hash'] != reference['map_hash'] or run['spawn'] != reference['spawn']
                or (not tracking and run['metrics']['tracking'] != reference['metrics']['tracking'])
                or run['metrics']['goals'] != reference['metrics']['goals']
                or any(math.dist(a, b) > .05 for a, b in starts)):
            parser.error('各组必须使用相同的地图、布货、起点和目标')
    stats = dict(compare=args.compare)
    for i, key in enumerate(keys):
        data = [pair[i]['metrics'] for pair in cases]
        stats[key] = dict(mean_duration=mean(m['duration_s'] for m in data),
                          mean_wait=mean(m['wait_s']['robot2'] for m in data),
                          mean_path_rms_mm=mean(v for m in data for v in m['path_rms_mm'].values()),
                          min_center=min(m['min_center_m'] for m in data))
    for field in ('mean_duration', 'mean_wait'):
        baseline = stats[keys[0]][field]
        stats[field+'_reduction_pct'] = 100*(1-stats[keys[1]][field]/baseline) if baseline else None
    report = {**stats, 'map_sha256': reference['map_hash'], 'seed': reference['spawn']['seed'],
              'pairs': [[dict(run=a['run'], **a['metrics']) for a in pair] for pair in cases],
              'delay': dict(run=delay['run'], **delay['metrics'])}
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out/'results.json').write_text(json.dumps(report, indent=2)+'\n')
    doc = Path(__file__).with_name('crossing.html').read_text()
    data = json.dumps(dict(cases=cases, delay=delay, stats=stats), separators=(',', ':'))
    (args.out/'index.html').write_text(doc.replace('/*DATA*/', data.replace('<', '\\u003c')))
    print(json.dumps(stats, indent=2))


if __name__ == '__main__':
    main()
