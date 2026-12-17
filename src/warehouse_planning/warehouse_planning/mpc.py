"""Sampled two-block predictive tracker for the forward phase of one segment."""
import math
import numpy as np


class SegmentMPC:
    """Recede at the navigation rate. Roll out 0.3 s + 0.5 s unicycle arcs."""

    def __init__(self):
        speeds = [.06, .075, .09, .12, .15, .18, .24, .30]
        turns = [-.45, -.28, -.16, -.08, -.04, 0., .04, .08, .16, .28, .45]
        v, w, tail, correction = (g.ravel() for g in np.meshgrid(
            speeds, turns, [0., .5, 1.], [-.5, 0., .5], indexing='ij'))
        self.v, self.w = v, w
        self.time = np.arange(1, 9)*.10
        first = self.time <= .301
        command = v[:, None]*np.where(first, 1., tail[:, None])
        # Approximate low-speed friction and slip in this Gazebo base.
        speed = .90*np.maximum(0., command-.04)
        rate = w[:, None]*np.where(first, 1., correction[:, None])
        # Precompute arcs in the current body frame, independent of map and yaw.
        phi = np.cumsum(rate*.10, axis=1)
        arc = speed*.10*np.sinc(rate*.05/np.pi)
        self.x = np.cumsum(arc*np.cos(phi-rate*.05), axis=1)
        self.y = np.cumsum(arc*np.sin(phi-rate*.05), axis=1)
        self.penalty = (.25*v**2+.0001)*w**2 + .00008*(w*correction-w)**2

    def control(self, pose, start, goal):
        x, y, yaw = pose
        dx, dy = goal[0]-x, goal[1]-y
        distance = math.hypot(dx, dy)
        if distance < 1e-8:
            return 0., 0.
        # Aim at the moving reference along the accepted segment. Near the dock
        # blend to the goal ray so residual lateral error does not dominate.
        sx, sy = goal[0]-start[0], goal[1]-start[1]
        length = math.hypot(sx, sy)
        along = max(0., min(length, (dx*sx+dy*sy)/length)) if length else 0.
        remaining = np.maximum(0., along-.234*self.time)
        blend = min(1., distance/.45)
        ray = np.maximum(0., 1.-.234*self.time/distance)
        rx = blend*(dx-sx*remaining/(length or 1.)) + (1.-blend)*dx*ray
        ry = blend*(dy-sy*remaining/(length or 1.)) + (1.-blend)*dy*ray
        c, s = math.cos(yaw), math.sin(yaw)
        ex = self.x - (rx*c+ry*s)
        ey = self.y - (ry*c-rx*s)
        cost = (ex**2+4.*ey**2).sum(axis=1) + self.penalty
        # Preserve a slow approach to a dock even when the reference saturates.
        cost[self.v > max(.06, .04+1.5*distance)] = np.inf
        i = int(np.argmin(cost))
        return float(self.v[i]), float(self.w[i])
