import numpy as np
import pytest
from warehouse_perception.inventory import clear_deck, inspect


def sample(depth=1.):
    return (np.zeros((100, 100, 3), np.uint8), np.full((100, 100), depth),
            [100., 0, 50, 0, 100., 50, 0, 0, 1.], np.diag([1., -1., -1.]),
            np.array([-.30, 0., 1.74]))


class Camera:
    def __init__(self, boxes, distances=1., centers=()):
        self.boxes = boxes
        self.depth = distances
        self.centers = iter(centers)

    def capture(self, io, count):
        return [sample(self.depth) for _ in range(count)]

    def detect(self, frames):
        return {'boxes': self.boxes, 'device': 'test'}

    def estimate_center(self, *args):
        return next(self.centers)


BOX = {'bbox': [10, 10, 80, 80], 'confidence': .95}


def test_clear_deck():
    assert clear_deck(sample(), (0, 0))
    assert not clear_deck(sample(), (1, 0))
    assert not clear_deck(sample(np.nan), (0, 0))
    assert not clear_deck(sample(.92), (0, 0))


@pytest.mark.parametrize('depth,state', [(1., 'empty'), (.92, 'uncertain'), (np.nan, 'uncertain')])
def test_no_detections_needs_depth(tmp_path, depth, state):
    result = inspect(None, (0, 0), tmp_path/'out', Camera([[]]*4, depth))
    assert result['state'] == state


def test_single_detection_blocks_empty(tmp_path):
    cam = Camera([[BOX], [], [], []], centers=[[0, 0, .78]])
    assert inspect(None, (0, 0), tmp_path/'out', cam)['state'] == 'uncertain'


def test_consistent_detections(tmp_path):
    for err, state in [(0., 'available'), (.02, 'uncertain')]:
        cam = Camera([[BOX]]*4, centers=[[0, 0, .78]]*3+[[err, 0, .78]])
        result = inspect(None, (0, 0), tmp_path/state, cam)
        assert result['state'] == state
        assert (tmp_path/state/'detection.png').exists() == (state == 'available')
