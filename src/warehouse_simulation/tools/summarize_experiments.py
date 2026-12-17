#!/usr/bin/env python3
"""Combine saved runs into reproducible tables without changing raw evidence."""
import argparse
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
from statistics import mean
import xml.etree.ElementTree as ET


def json_lines(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def summarize_trial(trial):
    result = json.loads((trial / "result.json").read_text())
    events = json_lines(next(trial.glob("*/events.jsonl")))
    config = json.loads((trial / "config.json").read_text())
    scene = ET.parse(next(trial.glob("*/fleet.world"))).getroot()
    stock = {m.get("name"): m.findtext("pose") for m in scene.findall("./world/model")
             if m.get("name", "").startswith("stock_")}
    world = scene.find("world")
    for node in list(world):
        temporary_model = node.tag == "model" and (
            node.get("name", "").startswith("stock_") or
            node.get("name") == "overhead_camera")
        if node.tag == "plugin" or temporary_model:
            world.remove(node)
    static_scene = ET.canonicalize(ET.tostring(scene, encoding="unicode"), strip_text=True)
    start = next(row["sim_s"] for row in events if row["phase"] == "ASSIGNED")
    end = events[-1]["sim_s"]
    delivery = [row for row in events if row["phase"] == "DELIVERED"]
    stations = {row["shelf"] for row in events if row["phase"] == "OBSERVE"}
    stations.update(row["station"] for row in events if row["phase"] == "PLACE")
    retry_enabled = any(row["phase"] == "PREGRASP" and "attempt" in row for row in events)
    result.update(trial=str(trial), seed=config["seed"], fault=config["fault"],
                  retry_enabled=retry_enabled, stock=stock,
                  static_scene_sha256=sha256(static_scene.encode()).hexdigest(),
                  release_scene_verified=any(row["phase"] == "RELEASE_SCENE_VERIFIED"
                                             for row in events),
                  orders=next(option.split(":=", 1)[1] for option in config["command"]
                              if option.startswith("orders:=")),
                  delivered_per_min=result["delivered_count"] * 60 / result["batch_sim_s"],
                  stations_per_min=len(stations) * 60 / result["batch_sim_s"],
                  max_placement_error_m=max((row["error_m"] for row in delivery), default=None),
                  lift_m=[row["lift_m"] for row in delivery])
    prefix = ("POSE_DROP", "LINK_STOPPED", "LINK_RESUMED")
    result["link_events"] = [row for row in events if row["phase"].startswith(prefix)]
    distances = {}
    with (trial / "poses.csv").open() as stream:
        previous = {}
        for row in csv.DictReader(stream):
            t = float(row["sim_s"])
            if not start <= t <= end:
                continue
            r, xy = row["robot"], (float(row["x"]), float(row["y"]))
            if r in previous:
                distances[r] = distances.get(r, 0.0) + math.dist(xy, previous[r])
            previous[r] = xy
    result["estimated_distance_m"] = distances
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evidence", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    fleet = [
        summarize_trial(p.parent)
        for kind in ("final", "fault")
        for p in sorted((args.evidence / kind).glob("*/result.json"))
    ]
    controller = []
    for path in sorted((args.evidence / "controller").glob("*/result.json")):
        result = json.loads(path.read_text())
        durations = [case["duration_sim_s"] for case in result["cases"] if case["arrived"]]
        result.update(trial=str(path.parent),
                      mean_leg_sim_s=mean(durations) if durations else None)
        controller.append(result)
    search = [
        dict(log=str(p),
             result=next((e for e in json_lines(p) if e["phase"] == "SEARCH_DONE"), None))
        for p in sorted((args.evidence / "search").glob("*/*/patrol.jsonl"))
    ]
    comparisons = []
    for serial in (r for r in fleet if r["robots"] == 1 and r["success"] and r["fault"] < 0):
        keys = ("seed", "orders", "stock", "static_scene_sha256", "retry_enabled",
                "release_scene_verified")
        matching = [multi for multi in fleet if multi["robots"] == 3 and multi["success"]
                    and multi["fault"] < 0 and all(serial[key] == multi[key] for key in keys)]
        if matching:
            multi = max(matching, key=lambda r: (Path(r["trial"]) / "result.json").stat().st_mtime)
            comparisons.append(dict(seed=serial["seed"], serial=serial["trial"],
                                    multi=multi["trial"], speedup=serial["batch_sim_s"] /
                                    multi["batch_sim_s"]))
    data = dict(fleet=fleet, controller=controller, search=search, comparisons=comparisons)
    (args.output / "results.json").write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n")
    with (args.output / "fleet.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        fields = ["robots", "seed", "fault", "orders", "success", "delivered_count", "batch_sim_s",
                  "batch_wall_s", "delivered_per_min", "stations_per_min",
                  "robot_collision_events", "static_obstacle_collision_events",
                  "max_placement_error_m", "trial"]
        writer = csv.DictWriter(stream, fields, extrasaction="ignore")
        writer.writeheader()
        for row in fleet:
            writer.writerow({**row, **row["contacts"]})


if __name__ == "__main__":
    main()
