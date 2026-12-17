#!/usr/bin/env python3
"""Compare joint dispatch and nearest pickup on all 3-7 occupied shelf sets.

Planning-only experiment. Both methods start at the same inspection endpoints,
use the same travel cost table, and optimize zone matching after picking sources.
"""
import argparse
from itertools import combinations, permutations
import json
from pathlib import Path
from statistics import mean
from tempfile import TemporaryDirectory

from warehouse_planning.routes import Roadmap, estimate
from warehouse_scheduler.assignment import dispatch, inspect_plan
from warehouse_simulation_v2.scene import SHELVES, STARTS, ZONES, static_layout
from warehouse_map import WarehouseMap


def greedy(robots, available, destinations, costs):
    crew, shelves = set(robots), set(available)
    pairs = []
    while crew:
        _, r, s = min((costs[r, s], r, s) for r in crew for s in shelves)
        crew.remove(r)
        shelves.remove(s)
        pairs.append((r, s))

    def objective(zones):
        trips = [costs[r, s]+costs[s, z] for (r, s), z in zip(pairs, zones)]
        return max(trips), sum(trips)

    zones = min(permutations(sorted(destinations)), key=objective)
    return {r: (s, z) for (r, s), z in zip(pairs, zones)}, objective(zones)[0]


def experiment():
    with TemporaryDirectory() as td:
        static_layout(Path(td))
        world = WarehouseMap(Path(td))
    road = Roadmap(world.planner)
    goals = world.goals
    costs = {(a, b): estimate(road.route(p, q), p[2])
             for a, p in {**STARTS, **goals}.items() for b, q in goals.items() if a != b}
    tours, _ = inspect_plan(STARTS, SHELVES, costs)
    endpoints = {r: path[-1] for r, path in tours.items()}
    for robot, endpoint in endpoints.items():
        for shelf in SHELVES:
            costs[robot, shelf] = costs[endpoint, shelf] if endpoint != shelf else 0.
    runs = []
    for size in range(3, 8):
        for inventory in combinations(sorted(SHELVES), size):
            baseline, old = greedy(STARTS, inventory, ZONES, costs)
            optimal, new = dispatch(STARTS, inventory, list(ZONES), costs)
            if new > old+1e-6:
                raise RuntimeError('joint assignment exceeded a feasible baseline')
            runs.append(dict(available=inventory, greedy=baseline, joint=optimal,
                             greedy_s=old, joint_s=new))
    base = mean(r['greedy_s'] for r in runs)
    joint = mean(r['joint_s'] for r in runs)
    improved = sum(r['joint_s']+1e-6 < r['greedy_s'] for r in runs)
    metrics = dict(cases=len(runs), improved=improved, ties=len(runs)-improved,
                   mean_greedy_s=round(base, 3), mean_joint_s=round(joint, 3),
                   reduction_pct=round((1-joint/base)*100, 2))
    return dict(scope='Offline estimated maximum travel time only. No grasping, stops for '
                      'other robots, or Gazebo execution. Equal weight per occupied subset.',
                endpoints=endpoints, metrics=metrics, cases=runs)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    results = experiment()
    if args.out:
        args.out.write_text(json.dumps(results, indent=2)+'\n')
    print(json.dumps(results['metrics'], indent=2))
