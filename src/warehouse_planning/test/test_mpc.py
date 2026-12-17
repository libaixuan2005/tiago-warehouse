import math

import pytest
from warehouse_planning.mpc import SegmentMPC


def test_cruise_then_slow_approach():
    mpc = SegmentMPC()
    assert mpc.control((0, 0, 0), [0, 0], [2, 0]) == (.30, 0.)
    assert .06 <= mpc.control((1.97, 0, 0), [0, 0], [2, 0])[0] <= .075
    assert mpc.control((2, 0, 0), [0, 0], [2, 0]) == (0., 0.)


def test_lateral_correction_and_rotational_symmetry():
    mpc = SegmentMPC()
    v, w = mpc.control((0, .04, 0), [0, 0], [2, 0])
    assert w < 0 and .045 <= v <= .30
    assert mpc.control((0, -.04, 0), [0, 0], [2, 0]) == (v, -w)
    assert mpc.control((-.04, 0, math.pi/2), [0, 0], [0, 2]) == pytest.approx((v, w))


def test_receding_horizon_corrects_offset_over_a_segment():
    pose = [0., .04, .02]
    mpc = SegmentMPC()
    for _ in range(180):
        x, y, yaw = pose
        if math.hypot(2-x, y) < .023:
            break
        v, w = mpc.control(pose, (0, 0), (2, 0))
        pose = [x+.05*v*math.cos(yaw), y+.05*v*math.sin(yaw), yaw+.05*w]
    assert math.hypot(2-pose[0], pose[1]) < .023
    assert abs(pose[1]) < .01
