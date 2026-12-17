#!/usr/bin/env python3
"""Compare three forward controllers on identical timed Gazebo crossing trials."""
import argparse
import json
import math
from pathlib import Path
from statistics import mean, stdev

from compare_crossings import snapshot

CONTROLLERS = ('rule', 'mpc', 'ppo')


def verify(run, reference, controller, delay, digest):
    m = run['metrics']
    if m['tracking'] != controller or m['policy'] != 'timed':
        raise ValueError('需要按 rule、mpc、ppo 顺序提供时间窗调度的日志')
    if m['leader_delay_s'] != delay or (delay and
            (not m['guard'] or abs(m['wait_s']['robot1']-delay) > .21)):
        raise ValueError('延误轮应实际暂停 12 秒并触发路口停车')
    if controller == 'ppo' and (not digest or digest != m['policy_sha256']):
        raise ValueError('PPO 权重与训练记录不符')
    if (run['map_hash'] != reference['map_hash'] or run['spawn'] != reference['spawn']
            or m['goals'] != reference['metrics']['goals']
            or any(math.dist(a, b) > .05 for a, b in zip(run['frames'][0][1],
                                                          reference['frames'][0][1]))):
        raise ValueError('地图、布货、起点或任务不一致')


def summarize(samples):
    duration = [m['duration_s'] for m in samples]
    errors = [mean(m['path_rms_mm'].values()) for m in samples]
    return dict(count=len(samples), mean_duration=mean(duration), duration_std=stdev(duration),
                mean_path_rms_mm=mean(errors), path_rms_std=stdev(errors),
                mean_wait=mean(m['wait_s']['robot2'] for m in samples),
                min_center=min(m['min_center_m'] for m in samples),
                max_dock_error_m=max(max(m['dock_error_m'].values()) for m in samples))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--training', type=Path, required=True)
    parser.add_argument('--group', nargs=3, type=Path, action='append', required=True)
    parser.add_argument('--delay', nargs=3, type=Path, required=True)
    args = parser.parse_args()
    groups = args.group + [args.delay]
    roots = [p.resolve() for group in groups for p in group]
    if len(args.group) < 2 or len(set(roots)) != len(roots):
        parser.error('至少两组独立重复，不能复用同一份日志')
    training = json.loads(args.training.read_text())
    runs = []
    for i, group in enumerate(groups):
        row = []
        for key, root in zip(CONTROLLERS, group):
            run = snapshot(root)
            if not runs and not row:
                reference = run
            verify(run, reference, key, 12 if i == len(args.group) else 0, training['sha256'])
            if key == 'ppo':
                log = (root.parent/'output.log').read_text()
                if log.count('SegmentPPO enabled sha256='+training['sha256']) != 3:
                    parser.error(f'无法确认三台车使用相同的 PPO 权重 {root}')
            row.append(run)
        runs.append(row)
    cases, delay = runs[:-1], runs[-1]
    stats = {key: summarize([g[i]['metrics'] for g in cases])
             for i, key in enumerate(CONTROLLERS)}
    stats['compare'] = 'ppo'

    def result(run):
        return dict(run=run['run'], **run['metrics'])

    report = dict(stats=stats, seed=reference['spawn']['seed'], map_sha256=reference['map_hash'],
                  groups=[[result(r) for r in g] for g in cases], delay=list(map(result, delay)),
                  training=training)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out/'results.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    doc = Path(__file__).with_name('crossing.html').read_text()
    data = json.dumps(dict(cases=cases, delay=delay, stats=stats, training=training),
                      allow_nan=False, separators=(',', ':'))
    (args.out/'index.html').write_text(doc.replace('/*DATA*/', data.replace('<', '\\u003c')))
    print(json.dumps(stats, indent=2))


if __name__ == '__main__':
    main()
