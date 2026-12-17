import math
import numpy as np

from warehouse_perception.blockage import Confirmation, detect_block


def face(x=1.6, y=0.):
    return np.array([(x, y+a) for a in np.linspace(-.23, .23, 18)])


def test_forward_and_rotated():
    assert np.allclose(detect_block(face(), [0, 0, 0], [3, 0], [], []),
                       [1.6, -.23, 1.6, .23])
    assert np.allclose(detect_block(face(), [1, 2, math.pi/2], [1, 6], [], []),
                       [.77, 3.6, 1.23, 3.6])


def test_ignore_map_peers_and_off_route_returns():
    def check(cloud, goal=(4, 0), walls=(), peers=()):
        return detect_block(cloud, [0, 0, 0], goal, walls, peers)
    assert check(face(), walls=[(1.9, 0., .60, .70)]) is None
    assert check(face(), peers=[(1.8, 0)]) is None
    assert check(face(y=.8)) is None
    assert check(face(), goal=(.7, 0)) is None
    assert check(face(), goal=(0, 4)) is None
    assert check(face()[:3]) is None
    assert check(face(x=3.3)) is None
    assert check(np.concatenate([face(y=.9), face()])) is not None


def test_confirm_fresh_consecutive_scans_only():
    c = Confirmation()
    b = [1., 2., 1., 2.4]
    for i in range(20):
        c.add(1., b)
    assert c.confirmed() is None and len(c.samples) == 1
    c.add(1.15, None)
    assert not c.samples
    for i in range(10):
        c.add(2.+i/10, b)
    assert c.confirmed() == b
    c.add(3., [2., 3., 2., 3.4])
    assert c.confirmed() is None
    c.add(5., b)
    assert c.confirmed() is None and len(c.samples) == 1
