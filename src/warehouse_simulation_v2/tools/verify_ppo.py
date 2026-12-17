#!/usr/bin/env python3
"""Compare exported NumPy action inference with the original Torch actor."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
import torch

from train_ppo import Actor, Segments

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'warehouse_planning'))
from warehouse_planning.ppo import SegmentPPO


def verify(folder):
    meta = json.loads((folder/'training.json').read_text())
    weights = Path(__file__).resolve().parents[2]/'warehouse_planning/models/segment_ppo.npz'
    policy = SegmentPPO(weights)
    if not policy.sha256 == meta['sha256'] == hashlib.sha256(
            (folder/'segment_ppo.npz').read_bytes()).hexdigest():
        raise ValueError('训练、导出和部署权重不一致')
    actor = Actor()
    actor.load_state_dict({name: torch.from_numpy(arr) for name, arr in policy.params.items()})
    env = Segments(4096, 72305)
    x, y, yaw = [a.numpy().astype(float) for a in env.state[:3]]
    with torch.no_grad():
        raw = actor(env.observe()).tanh().numpy()
    actions = np.column_stack((.18+.12*raw[:, 0], .45*raw[:, 1]))
    outputs = []
    for i, theta in enumerate(np.linspace(-math.pi, math.pi, env.n)):
        c, s = math.cos(theta), math.sin(theta)
        start = (-2*c, -2*s)
        pose = (-x[i]*c-y[i]*s, -x[i]*s+y[i]*c, theta+yaw[i])
        outputs.append(policy.control(pose, start, (0., 0.)))
    delta = np.max(np.abs(actions-np.asarray(outputs)), axis=0)
    if not np.all(delta < 1e-6):
        raise ValueError(f'推理偏差超限 {delta}')
    return dict(samples=env.n, sha256=policy.sha256, max_v_error=float(delta[0]),
                max_w_error=float(delta[1]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('training', type=Path)
    args = parser.parse_args()
    print(json.dumps(verify(args.training), indent=2))
