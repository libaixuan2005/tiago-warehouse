#!/usr/bin/env python3
"""Score three independent dock arrivals using synchronized Gazebo model states."""
import argparse
from itertools import combinations
import json
import math
from pathlib import Path

from warehouse_planning.windows import CLEARANCE, occupancy


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line]


def hit(a, b, c, d):
    def side(p, q, point):
        return (q[0]-p[0])*(point[1]-p[1]) - (q[1]-p[1])*(point[0]-p[0])
    return side(a, b, c)*side(a, b, d) < 0 and side(c, d, a)*side(c, d, b) < 0


def path_error_mm(model, robot, route):
    """Sample by distance so a long stationary wait cannot reduce the RMS error."""
    samples = []
    previous = None
    for _, frame in model:
        p = frame[robot]
        if previous is not None and math.dist(previous, p) < .05:
            continue
        previous = p
        nearest = math.inf
        for (x, y), (u, v) in zip(route, route[1:]):
            dx, dy = u-x, v-y
            t = ((p[0]-x)*dx + (p[1]-y)*dy) / (dx*dx + dy*dy or 1.)
            t = min(1., max(0., t))
            nearest = min(nearest, math.dist(p, (x+t*dx, y+t*dy)))
        samples.append(nearest)
    return round(1000*math.sqrt(sum(d*d for d in samples)/len(samples)), 2)


def evaluate(root):
    summary = json.loads((root/'mission/summary.json').read_text())
    events = rows(root/'mission/events.jsonl')
    start = next(e for e in events if e['phase'] == 'CROSS_START')
    begin, end = start['sim_s'], events[-1]['sim_s']
    robots = sorted(start['goals'])
    model = [(t, p) for t, p in rows(root/'evaluation/positions.jsonl') if begin <= t <= end]
    if not model:
        raise RuntimeError('Gazebo 模型位置记录缺失')
    nearest, at, pair = min((math.dist(p[a], p[b]), t, [a, b])
                            for t, p in model for a, b in combinations(robots, 2))
    gap = max(b-a for a, b in zip([begin]+[t for t, _ in model], [t for t, _ in model]+[end]))
    routes, docked, release, held, waiting = {}, {}, {}, {}, {r: 0. for r in robots}
    for e in events:
        robot, phase, t = e.get('robot'), e['phase'], e['sim_s']
        if phase in ('SLOT_HOLD', 'TRAFFIC_WAIT'):
            held.setdefault(robot, t)
        if phase in ('SLOT_OPEN', 'RESERVED') and robot in held:
            waiting[robot] += t-held.pop(robot)
        if phase == 'RESERVED':
            routes[robot] = e['path']
        if phase == 'DOCKED' and e['station'] == start['goals'][robot]:
            docked[robot] = round(t-begin, 3)
    for r in robots:
        release[r] = next((round(t-begin, 3) for t, p in model
                           if math.dist(p[r], model[0][1][r]) >= .05), None)
    first, second = routes.get('robot1', []), routes.get('robot2', [])
    crossed = any(hit(a, b, c, d) for a, b in zip(first, first[1:])
                  for c, d in zip(second, second[1:]))
    errors = {r: round(math.dist(model[-1][1][r], routes[r][-1]), 4) for r in routes}
    # Measure when a base reaches the clearance buffer of the OTHER accepted
    # route. Use actual Gazebo centers and never feed these back to navigation.
    intervals = {}
    for robot, opposite in [('robot1', second), ('robot2', first)]:
        stamps = [t for t, p in model if occupancy([p[robot]], opposite) is not None]
        if stamps:
            intervals[robot] = [round(stamps[0]-begin, 3), round(stamps[-1]-begin, 3)]
    separation = None
    if len(intervals) == 2:
        separation = round(intervals['robot2'][0]-intervals['robot1'][1], 3)
    delay = start.get('leader_delay', 0.)
    guard = any(e['phase'] == 'SLOT_HOLD' and e.get('reason') == 'occupied:robot1'
                and e.get('robot') == 'robot2' for e in events)
    ok = (summary['success'] and crossed and sorted(docked) == robots and not held
          and all((summary.get('contacts') or {}).get(k) == 0 for k in
                  ('robot_collision_events', 'static_obstacle_collision_events'))
          and separation is not None and separation > 0
          and (delay < 12. or guard)
          and len(routes) == len(robots) and max(errors.values()) < .09
          and nearest >= CLEARANCE and gap < .5 and all(t is not None for t in release.values()))
    return dict(passed=ok, policy=summary['traffic'], goals=start['goals'], paths_cross=crossed,
                tracking=summary.get('tracking', 'rule'),
                policy_sha256=summary.get('policy_sha256'),
                path_rms_mm={r: path_error_mm(model, r, path) for r, path in routes.items()},
                duration_s=round(end-begin, 3), wait_s={r: round(t, 3) for r, t in waiting.items()},
                departure_s=release, docked_s=docked, dock_error_m=errors, closest_pair=pair,
                min_center_m=round(nearest, 4), closest_at_s=round(at-begin, 3),
                min_crossing_pair_m=round(min(math.dist(p['robot1'], p['robot2'])
                                               for _, p in model), 4),
                path_lengths_m={r: round(sum(math.dist(a, b) for a, b in zip(route, route[1:])), 3)
                                for r, route in routes.items()},
                occupied_s=intervals, separation_s=separation, leader_delay_s=delay, guard=guard,
                samples=len(model), max_sample_gap_s=round(gap, 3), contacts=summary['contacts'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    root = parser.parse_args().run.resolve()
    report = evaluate(root)
    output = json.dumps(report, ensure_ascii=False, indent=2)
    (root/'evaluation/crossing.json').write_text(output+'\n')
    print(output, root)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
