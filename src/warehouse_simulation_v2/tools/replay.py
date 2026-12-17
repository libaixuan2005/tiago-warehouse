#!/usr/bin/env python3
"""Render telemetry and the original camera evidence into a standalone offline HTML file."""
import argparse
import base64
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def read_rows(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def scene(root):
    layout = ET.parse(root/'layout/worlds/warehouse_cross.world')
    docks = {}
    for obj in layout.findall('world/include'):
        if obj.findtext('uri') == 'model://warehouse_shelf':
            docks[obj.findtext('name')] = list(map(float, obj.findtext('pose').split()[:2]))
    for obj in layout.findall('world/model'):
        if obj.get('name').startswith('packing_'):
            docks[obj.get('name')[-1]] = list(map(float, obj.findtext('pose').split()[:2]))
    return docks


def payload(root):
    mission = root/'mission'
    events = read_rows(mission/'events.jsonl')
    path = root/'evaluation/roadblock.json'
    fixture = json.loads(path.read_text()) if path.exists() else None
    metrics = root/'evaluation/metrics.json'
    frames = {}
    for event in events:
        if event['phase'] != 'OBSERVED':
            continue
        key = event['station']
        folder = mission/event['robot']/(key+'_'+str(event['attempt']))
        file = folder/'detection.png'
        if not file.exists():
            file = folder/'camera.png'
        if file.exists():
            frames[key] = 'data:image/png;base64,' + base64.b64encode(file.read_bytes()).decode()
    return dict(poses=read_rows(mission/'poses.jsonl'), events=events, docks=scene(root),
                fixture=fixture, metrics=json.loads(metrics.read_text()) if metrics.exists() else None,
                summary=json.loads((mission/'summary.json').read_text()), frames=frames)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    root = args.run.resolve()
    data = json.dumps(payload(root), ensure_ascii=False, separators=(',', ':')).replace('<', '\\u003c')
    page = Path(__file__).with_name('replay.html').read_text().replace('/*DATA*/', data)
    output = args.output or root/'replay.html'
    output.write_text(page)
    print(output)


if __name__ == '__main__':
    main()
