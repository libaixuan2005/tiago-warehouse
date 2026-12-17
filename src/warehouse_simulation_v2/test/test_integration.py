import json
import math
import xml.etree.ElementTree as ET

import pytest

from warehouse_simulation_v2.scene import SHELVES, STARTS, ZONES, build, sample_stock
from warehouse_simulation_v2.traffic import Traffic
from warehouse_planning.routes import Roadmap
from warehouse_map import WarehouseMap


def test_random_stock():
    assert sample_stock(42) == sample_stock(42)
    assert sample_stock(42) != sample_stock(43)
    assert sample_stock(42, 0) == {}
    assert len(sample_stock(42, 9)) == 9
    with pytest.raises(ValueError):
        sample_stock(42, 10)
    for seed in range(100):
        stock = sample_stock(seed)
        assert 3 <= len(stock) <= 7
        for name, row in stock.items():
            x, y = SHELVES[name]
            assert -.33 < row['x']-x < -.27
            assert abs(row['y']-y) <= .13
            assert abs(row['yaw']) <= .10


def test_layout_independent_of_stock(tmp_path):
    for seed in [42, 7]:
        root = tmp_path/str(seed)
        path, _ = build(root, str(seed))
        world = ET.parse(path).find('world')
        names = [m.get('name') for m in world.findall('model')]
        trace = world.find("plugin[@name='warehouse_contact_trace']")
        assert trace.findtext('output') == str(root/'evaluation/contacts.tsv')
        stock = json.loads((root/'evaluation/spawn.json').read_text())['stock']
        assert sorted(n for n in names if n.startswith('stock_')) == sorted('stock_'+s for s in stock)
        assert set(stock) <= set(SHELVES)
    a, b = [(tmp_path/s/'layout/worlds/warehouse_cross.world').read_bytes() for s in ['42', '7']]
    assert a == b and b'stock_' not in a


def test_docks_reachable(tmp_path):
    build(tmp_path, '0', '0')
    world = WarehouseMap(tmp_path/'layout')
    assert set(world.goals) == set(SHELVES) | set(ZONES)
    road = Roadmap(world.planner)
    for start in {**STARTS, **world.goals}.values():
        for dock in world.goals.values():
            route = road.route(start, dock)
            assert route[-1] == dock[:2] and len(route) >= 2
            assert all(world.planner.line_free(a, b) for a, b in zip(route, route[1:]))


def test_release_only_passed_sections(tmp_path):
    build(tmp_path, '7')
    world = WarehouseMap(tmp_path/'layout')
    world.roadmap = Roadmap(world.planner)
    traffic = Traffic(world, STARTS, lambda *args, **kwargs: None)
    for robot, p in STARTS.items():
        traffic.update(robot, p[:2])
    original = traffic.reserve('robot1', 'shelf1', timeout=.5)
    assert len(original) >= 3
    traffic.update('robot1', original[1])
    assert len(traffic.active['robot1']) == len(original)-1
    assert math.dist(traffic.active['robot1'][0], original[1]) == 0.
    traffic.arrived('robot1')
    assert not traffic.active
    traffic.cancel()
    with pytest.raises(RuntimeError):
        traffic.reserve('robot1', 'shelf2')
