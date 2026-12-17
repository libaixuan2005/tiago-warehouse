"""Inference for the trained, bounded PPO forward policy. No training imports in ROS."""
import hashlib
from io import BytesIO
import math
from pathlib import Path

import numpy as np


def observation(pose, start, goal):
    """Transform ROS coordinates into the training segment's local frame."""
    x, y, yaw = pose
    dx, dy = goal[0]-x, goal[1]-y
    d = math.hypot(dx, dy)
    heading = math.atan2(goal[1]-start[1], goal[0]-start[0])
    offset = math.sin(heading)*dx - math.cos(heading)*dy
    relative = math.remainder(yaw-heading, 2*math.pi)
    bearing = math.remainder(math.atan2(dy, dx)-yaw, 2*math.pi)
    blend = min(1., d/.4)
    features = [2.*min(d/s, 1.)-1. for s in (.12, .4, 1.6)] + [
        bearing/.14, -offset*blend/.05, -relative*blend/.20]
    return np.clip(np.asarray(features, dtype=np.float32), -2., 2.)


class SegmentPPO:
    def __init__(self, weights=None):
        if weights is None:
            from ament_index_python.packages import get_package_share_directory
            weights = Path(get_package_share_directory('warehouse_planning'))/'models/segment_ppo.npz'
        raw = Path(weights).read_bytes()
        self.sha256 = hashlib.sha256(raw).hexdigest()
        shapes = {'speed.0.weight': (24, 3), 'speed.0.bias': (24,),
                  'speed.2.weight': (1, 24), 'speed.2.bias': (1,),
                  'turn.0.weight': (24, 3), 'turn.2.weight': (1, 24)}
        with np.load(BytesIO(raw), allow_pickle=False) as data:
            self.params = {key: data[key] for key in shapes}
        for key, arr in self.params.items():
            if arr.shape != shapes[key] or arr.dtype != np.float32 or not np.isfinite(arr).all():
                raise ValueError(f'Invalid PPO weights for {key}')

    def control(self, pose, start, goal):
        if math.dist(pose[:2], goal[:2]) < 1e-8:
            return 0., 0.
        state = observation(pose, start, goal)
        if not np.isfinite(state).all():
            return 0., 0.
        p = self.params
        speed = np.tanh(p['speed.0.weight'] @ state[:3]+p['speed.0.bias'])
        turn = np.tanh(p['turn.0.weight'] @ state[3:])
        v = (p['speed.2.weight'] @ speed+p['speed.2.bias']).item()
        w = (p['turn.2.weight'] @ turn).item()
        return .18+.12*math.tanh(v), .45*math.tanh(w)
