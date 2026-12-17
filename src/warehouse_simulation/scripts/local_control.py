"""Rule speeds and a piecewise linear imitation policy for the same controller."""
import json
import math

import numpy as np


def rule_linear(distance):
    return max(0.045, min(0.30, 1.15 * distance))


def rule_angular(angle):
    return max(-0.65, min(0.65, 1.65 * float(angle)))


class ImitationController:
    def __init__(self, path):
        model = json.loads(path.read_text())
        self.distance_m = model["distance_m"]
        self.linear_m_s = model["linear_m_s"]
        self.heading_rad = model["heading_rad"]
        self.angular_rad_s = model["angular_rad_s"]

    def linear(self, distance):
        speed = float(np.interp(distance, self.distance_m, self.linear_m_s))
        return max(0.045, min(0.30, speed))

    def angular(self, angle):
        speed = float(np.interp(abs(angle), self.heading_rad, self.angular_rad_s))
        return math.copysign(min(0.65, max(0.0, speed)), angle) if angle else 0.0
