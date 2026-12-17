#!/usr/bin/env python3
"""Summarize a declared experiment matrix, retaining every attempted batch."""
import argparse
import csv
import json
from pathlib import Path
from statistics import mean, stdev
import xml.etree.ElementTree as ET

from summarize_experiments import json_lines, summarize_trial


def spread(values):
    return dict(n=len(values), mean=mean(values) if values else None,
                standard_deviation=stdev(values) if len(values) > 1 else None,
                minimum=min(values) if values else None, maximum=max(values) if values else None)


def empty_observations(workspace, cases):
    rows = []
    for case in cases:
        folder = workspace / case["trial"]
        world = ET.parse(next(folder.glob("*/*.world"))).find("world")
        raw = world.findtext(f"include[name='{case['station']}']/pose")
        sx, sy = map(float, raw.split()[:2])
        for obj in world.findall("model"):
            if obj.get("name", "").startswith("stock_"):
                x, y = map(float, obj.findtext("pose").split()[:2])
                if abs(x - (sx - 0.29)) < 0.3 and abs(y - sy) < 0.4:
                    raise ValueError(f"Declared empty shelf contains stock: {case}")
        if case["kind"] == "vision":
            log = (folder / "output.log").read_text()
            detected = "[robot1_delivery]: BOX_LOCATED" in log
            observed = detected or "[robot1_delivery]: NO_TARGET" in log
        else:
            events = json_lines(next(folder.glob("*/patrol.jsonl")))
            detected = any(e.get("report", {}).get("station") == case["station"] for e in events)
            observed = detected or any(e["phase"] == "NO_TARGET" and
                                       e["station"] == case["station"] for e in events)
        rows.append(dict(**case, expected_present=False, observed=observed, detected=detected))
    return rows


def communication_runs(workspace, planned, final):
    rows = []
    for case in planned:
        folder = workspace / case["trial"]
        row = dict(case, completed=False, recovered=False)
        if not (folder / "result.json").exists():
            row["state"] = "RUNNER_FAILED" if final else "PENDING"
            rows.append(row)
            continue
        batch = summarize_trial(folder)
        events = batch["link_events"]
        begins = [e["sim_s"] for e in events if e["phase"] == "POSE_DROP_START"]
        ends = [e["sim_s"] for e in events if e["phase"] == "POSE_DROP_END"]
        row.update(state="COMPLETED", completed=True, delivery_success=batch["success"],
                   delivered_count=batch["delivered_count"], contacts=batch["contacts"])
        if begins and ends:
            began, ended = begins[0], ends[0]
            stops = {e["robot"]: e["sim_s"] for e in events if e["phase"] == "LINK_STOPPED"
                     and began <= e["sim_s"] < ended}
            resumes = {e["robot"]: e["sim_s"] for e in events if e["phase"] == "LINK_RESUMED"
                       and ended <= e["sim_s"] <= ended + 3}
            row.update(drop_duration_sim_s=ended - began, stopped_robots=sorted(stops),
                       resumed_robots=sorted(resumes),
                       stop_latency_sim_s=max(stops.values()) - began if stops else None,
                       resume_latency_sim_s=max(resumes.values()) - ended if resumes else None)
            row["recovered"] = batch["success"] and len(stops) == len(resumes) == 3
        rows.append(row)
    return rows


def collect(workspace, manifest, final=False):
    rows, batches, observations = [], {}, []
    for planned in manifest["runs"]:
        folder = workspace / planned["trial"]
        row = dict(planned)
        # A missing latest retry must never fall back to an earlier completed run.
        batches.pop((str(planned["seed"]), planned["robots"]), None)
        if not (folder / "result.json").exists():
            row.update(state="RUNNER_FAILED" if final else "PENDING", success=False,
                       delivered_count=0, batch_sim_s=None, batch_wall_s=None,
                       robot_collision_events=None, static_obstacle_collision_events=None)
        else:
            batch = summarize_trial(folder)
            if str(planned["seed"]) != str(batch["seed"]) or planned["robots"] != batch["robots"]:
                raise ValueError(f"Declared matrix disagrees with {folder}")
            batches[(str(planned["seed"]), planned["robots"])] = batch
            row.update(state="COMPLETED", success=batch["success"],
                       delivered_count=batch["delivered_count"],
                       batch_sim_s=batch["batch_sim_s"], batch_wall_s=batch["batch_wall_s"],
                       **batch["contacts"])
            for event in json_lines(next(folder.glob("*/events.jsonl"))):
                robot = event.get("robot")
                if event["phase"] == "OBSERVE":
                    if "stock_" + event["shelf"] not in batch["stock"]:
                        raise ValueError("Observed fleet source is absent from saved stock")
                    observations.append(dict(trial=planned["trial"], robot=robot,
                                             source=event["shelf"], detected=False,
                                             expected_present=True, start_s=event["elapsed_s"]))
                elif event["phase"] == "BOX_LOCATED":
                    matches = [o for o in observations if o["trial"] == planned["trial"]
                               and o["robot"] == robot and not o["detected"]]
                    if matches:
                        began = matches[-1]
                        began.update(detected=True,
                                     latency_s=event["elapsed_s"] - began["start_s"])
            # These slots are explicitly stocked by the saved fleet.world.
        rows.append(row)
    modes = {}
    for robot_count in (1, 3):
        group = [row for row in rows if row["robots"] == robot_count]
        successful = [row for row in group if row["state"] == "COMPLETED" and row["success"]]
        modes[str(robot_count)] = dict(
            planned=len(group), completed=sum(r["state"] == "COMPLETED" for r in group),
            successful=len(successful),
            batch_success_rate=len(successful) / len(group),
            delivery_success_rate=sum(r["delivered_count"] for r in group) / (3 * len(group)),
            successful_batch_sim_s=spread([r["batch_sim_s"] for r in successful]),
            successful_batch_wall_s=spread([r["batch_wall_s"] for r in successful]),
            collision_metrics_complete=all(r["robot_collision_events"] is not None and
                                           r["static_obstacle_collision_events"] is not None
                                           for r in group),
            robot_collision_events=sum(r["robot_collision_events"] or 0 for r in group),
            static_obstacle_collision_events=sum(
                r["static_obstacle_collision_events"] or 0 for r in group))
    pairs = []
    for seed in manifest["seeds"]:
        one, three = batches.get((str(seed), 1)), batches.get((str(seed), 3))
        if one is None or three is None:
            continue
        keys = ("seed", "orders", "stock", "static_scene_sha256", "release_scene_verified")
        matched = all(one[key] == three[key] for key in keys)
        if not matched:
            raise ValueError(f"Unmatched scenes for seed {seed}")
        pairs.append(dict(seed=seed, single_sim_s=one["batch_sim_s"],
                          multi_sim_s=three["batch_sim_s"], matched_conditions=matched,
                          both_successful=one["success"] and three["success"],
                          speedup=one["batch_sim_s"] / three["batch_sim_s"]
                          if one["success"] and three["success"] else None))
    valid = [pair for pair in pairs if pair["both_successful"]]
    ratio = None
    if valid:
        ratio = mean(p["single_sim_s"] for p in valid) / mean(p["multi_sim_s"] for p in valid)
    empty = empty_observations(workspace, manifest.get("empty_shelf_observations", []))
    verified_empty = [row for row in empty if row["observed"]]
    links = communication_runs(workspace, manifest.get("fault_runs", []), final)
    return dict(description=manifest["description"], seeds=manifest["seeds"],
                runs=rows, modes=modes, pairs=pairs, paired_mean_time_ratio=ratio,
                target_observations=observations,
                empty_shelf_observations=empty,
                communication=dict(
                    runs=links, recovered=sum(r["recovered"] for r in links), planned=len(links),
                    recovery_rate=mean(r["recovered"] for r in links) if links else None),
                perception=dict(positive_slots_observed=len(observations),
                                stable_detections=sum(o["detected"] for o in observations),
                                empty_slots_observed=len(verified_empty),
                                empty_false_positives=sum(o["detected"] for o in verified_empty),
                                empty_false_positive_rate=mean(
                                    o["detected"] for o in verified_empty)
                                if verified_empty else None,
                                conditional_target_recall=mean(o["detected"] for o in observations)
                                if observations else None,
                                stable_detection_latency_s=spread(
                                    [o["latency_s"] for o in observations if o["detected"]])),
                final=final)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--final", action="store_true")
    args = parser.parse_args()
    result = collect(args.workspace, json.loads(args.manifest.read_text()), args.final)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "repeat_results.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    fields = ("seed", "robots", "state", "success", "delivered_count", "batch_sim_s",
              "batch_wall_s", "robot_collision_events", "static_obstacle_collision_events",
              "trial")
    target = args.output / "repeat_results.csv"
    with target.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(result["runs"])
    print(json.dumps(result["modes"], ensure_ascii=False))


if __name__ == "__main__":
    main()
