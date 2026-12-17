import math

import numpy as np
import pytest

from warehouse_planning.ppo import SegmentPPO, observation


def test_straight_line_braking_and_stop():
    policy = SegmentPPO()
    far, steer = policy.control((0., 0., 0.), (0., 0.), (2., 0.))
    near, turn = policy.control((1.97, 0., 0.), (0., 0.), (2., 0.))
    assert .06 <= near < far <= .30 and turn == steer == 0.
    assert policy.control((2., 0., 0.), (0., 0.), (2., 0.)) == (0., 0.)


def test_ppo_tracks_both_sides_and_wraps_angle():
    policy = SegmentPPO()
    v, w = policy.control((0., .02, 0.), (0., 0.), (1., 0.))
    assert w < 0
    assert policy.control((0., -.02, 0.), (0., 0.), (1., 0.)) == (v, -w)
    assert policy.control((0., -.02, -math.pi), (0., 0.), (-1., 0.)) == pytest.approx((v, w))
    assert observation((0., .02, 0.), (0., 0.), (1., 0.))[4] == pytest.approx(-.4)


def test_deterministic_action_bounds_over_random_segments():
    policy = SegmentPPO()
    rng = np.random.default_rng(42)
    for yaw, offset, x in rng.uniform([-.12, -.04, .04], [.12, .04, 4.], (150, 3)):
        args = (0., offset, yaw), (-1., 0.), (x, 0.)
        a = policy.control(*args)
        assert a == policy.control(*args)
        assert .06 <= a[0] <= .30 and abs(a[1]) <= .45


@pytest.mark.parametrize('invalid', [np.full((24, 3), np.nan, np.float32), np.zeros(2, np.float32)])
def test_bad_weights_rejected_before_command(tmp_path, invalid):
    payload = SegmentPPO().params
    payload['speed.0.weight'] = invalid
    np.savez(tmp_path/'broken.npz', **payload)
    with pytest.raises(ValueError):
        SegmentPPO(tmp_path/'broken.npz')
