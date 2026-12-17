"""Extract previously unmapped returns on the current driving segment."""
import math

import numpy as np


def detect_block(points, pose, waypoint, rectangles, peers):
    """Return the visible face bounds in course_map. Points are in the base frame."""
    if len(points) < 5:
        return None
    x, y, yaw = pose
    vec = np.asarray(waypoint[:2]) - (x, y)
    length = np.linalg.norm(vec)
    if length < .45:
        return None
    forward = vec/length
    c, s = math.cos(yaw), math.sin(yaw)
    # Wait for a scan facing the direction of travel, including after turning.
    if forward @ (c, s) < .965:
        return None
    local = np.asarray(points)
    keep = (local[:, 0] > .25) & (local[:, 0] < 2.6)
    cloud = local[keep] @ np.array([[c, s], [-s, c]]) + (x, y)
    keep = np.isfinite(cloud).all(axis=1)
    for cx, cy, w, h in rectangles:
        keep &= ((np.abs(cloud[:, 0]-cx) > w/2+.10)
                 | (np.abs(cloud[:, 1]-cy) > h/2+.10))
    for peer in peers:
        keep &= np.linalg.norm(cloud-np.asarray(peer[:2]), axis=1) > .65
    cloud = cloud[keep]
    if len(cloud) < 5:
        return None
    # A wall beside the route must not trigger a stop, even if very close.
    gaps = np.linalg.norm(np.diff(cloud, axis=0), axis=1) > .13
    choices = []
    for group in np.split(cloud, np.flatnonzero(gaps)+1):
        if len(group) < 5:
            continue
        along = (group-(x, y)) @ forward
        across = np.abs((group-(x, y)) @ [-forward[1], forward[0]])
        hits = (along > .30) & (along < min(2.15, length+.25)) & (across < .40)
        if hits.sum() < 3:
            continue
        bounds = np.r_[group.min(axis=0), group.max(axis=0)]
        choices.append((float(along[hits].min()), bounds.tolist()))
    return min(choices)[1] if choices else None


class Confirmation:
    """Debounce short interruptions using new laser timestamps, not timer ticks."""
    def __init__(self):
        self.samples = []
        self.last = -math.inf

    def add(self, stamp, bounds):
        if stamp <= self.last:
            return
        if (bounds is None or stamp-self.last > .35 or
                (self.samples and math.dist(bounds, self.samples[-1][1]) > .22)):
            self.samples.clear()
        self.last = stamp
        if bounds is not None:
            self.samples.append((stamp, bounds))
            self.samples = self.samples[-40:]

    def confirmed(self):
        if len(self.samples) < 4 or self.last-self.samples[0][0] < .7:
            return None
        return np.median([b for _, b in self.samples], axis=0).tolist()
