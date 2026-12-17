"""Continuous corridor intersections and prioritized time-window reservations.

Arc length is measured from each robot's live pose along its remaining route.
"""
from dataclasses import dataclass, field
import hashlib
import json
import math

CLEARANCE = 1.08
BRAKE_MARGIN = .45
HEADWAY = .6
CRUISE = .23   # Measured straight-line motion, lower than the .30 m/s command limit.


def route_key(path):
    data = json.dumps(path, separators=(',', ':'), allow_nan=False).encode()
    return hashlib.sha256(data).hexdigest()[:20]


def clip(lo, hi, p, rate, lower, upper):
    """Intersect [lo, hi] with lower <= p + rate*s <= upper."""
    if abs(rate) < 1e-12:
        return (lo, hi) if lower <= p <= upper else (1., 0.)
    a, b = (lower-p)/rate, (upper-p)/rate
    return max(lo, min(a, b)), min(hi, max(a, b))


def capsule(a, b, c, d, radius):
    """Distances on segment AB within radius of the finite segment CD."""
    length = math.dist(a, b)
    vx, vy = ((b[0]-a[0])/length, (b[1]-a[1])/length) if length else (1., 0.)
    pieces = []
    # End caps also cover stationary peers and zero-length route segments.
    for x, y in (c, d):
        along = (x-a[0])*vx + (y-a[1])*vy
        across = (x-a[0])*vy - (y-a[1])*vx
        if abs(across) <= radius:
            delta = math.sqrt(max(0., radius**2-across**2))
            pieces.append((max(0., along-delta), min(length, along+delta)))
    size = math.dist(c, d)
    if size:
        ux, uy = (d[0]-c[0])/size, (d[1]-c[1])/size
        dx, dy = a[0]-c[0], a[1]-c[1]
        lo, hi = clip(0., length, dx*ux+dy*uy, vx*ux+vy*uy, 0., size)
        pieces.append(clip(lo, hi, dx*uy-dy*ux, vx*uy-vy*ux, -radius, radius))
    valid = [(lo, hi) for lo, hi in pieces if lo <= hi]
    if valid:
        return min(a for a, _ in valid), max(b for _, b in valid)
    return None


def segments(path):
    if len(path) == 1:
        yield path[0], path[0]
    else:
        yield from zip(path, path[1:])


def occupancy(path, peer, clearance=CLEARANCE):
    """Conservative envelope from first entry to final exit, including repeats."""
    start, last, distance = math.inf, -math.inf, 0.
    for a, b in segments(path):
        for c, d in segments(peer):
            bounds = capsule(a, b, c, d, clearance)
            if bounds is not None:
                start = min(start, distance+bounds[0])
                last = max(last, distance+bounds[1])
        distance += math.dist(a, b)
    return None if start == math.inf else (start, last)


def eta(path, yaw, remaining):
    """Predicted seconds to a specified arc length, including turns and braking."""
    elapsed = 0.
    for a, b in segments(path):
        length = math.dist(a, b)
        if length < 1e-8:
            continue
        heading = math.atan2(b[1]-a[1], b[0]-a[0])
        elapsed += abs(math.remainder(heading-yaw, 2*math.pi))/.65
        if remaining <= length:
            return elapsed + max(0., remaining)/CRUISE
        elapsed += length/CRUISE + 1.4
        remaining -= length
        yaw = heading
    return elapsed


@dataclass
class Slot:
    key: str
    launch: float
    leaders: dict
    reason: str = ''
    corridors: dict = field(default_factory=dict)


def schedule(path, yaw, now, peers):
    """Earliest departure respecting every earlier corridor's exit plus headway.

    Each peer is (id, remaining path, current heading, committed slot or None).
    A stationary or terminal conflict cannot be resolved by shifting time.
    """
    start, leaders, windows, blockers = now, {}, [], []
    corridors = {}
    for name, other, heading, slot in peers:
        own = occupancy(path, other)
        if own is None:
            continue
        if (slot is None or own[0] < BRAKE_MARGIN
                or occupancy([other[-1]], path) is not None):
            blockers.append(name)
            continue
        prior = occupancy(other, path)
        if prior is None:  # A tangency with numerically ambiguous boundaries.
            blockers.append(name)
            continue
        depart = max(now, slot.launch)
        exit_at = depart + eta(other, heading, prior[1])
        entry = eta(path, yaw, own[0])
        start = max(start, exit_at+HEADWAY-entry)
        leaders[name] = slot.key
        corridors[name] = tuple(map(tuple, other))
        windows.append(dict(leader=name, leader_exit_s=exit_at,
                            entry_s=entry, exit_s=eta(path, yaw, own[1]),
                            first_conflict_m=own[0]))
    for w in windows:
        w['entry_s'] += start
        w['exit_s'] += start
    return Slot(route_key(path), start, leaders, corridors=corridors), windows, blockers


def stop_reason(slot, now, path, live):
    if now < slot.launch:
        return 'window'
    for name, key in slot.leaders.items():
        peer = live.get(name)
        if peer and peer[0].key == key:
            # The leader's remaining path shrinks as it leaves the crossing.
            # Keep the follower's stop line fixed until the *whole* corridor clears.
            entry = occupancy(path, slot.corridors[name])
            if (entry is not None and entry[0] <= BRAKE_MARGIN
                    and occupancy(peer[1], path) is not None):
                return 'occupied:'+name
    return ''
