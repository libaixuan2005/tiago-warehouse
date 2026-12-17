"""Produce an empty navigation map, then populate a separate Gazebo world."""
import copy
import json
import math
import random
import secrets
import shutil
import xml.etree.ElementTree as ET

from course_warehouse.world import add_item
from .legacy import SHARE
from delivery_scene import SIZE, cargo_position

STARTS = {'robot1': [-5.25, 0.0, 0.0], 'robot2': [-1.6, -6.2, math.pi / 2],
          'robot3': [4.5, 6.0, -math.pi / 2]}
# Only the start poses and destinations are fixed. The planner generates all paths.
CROSS_STARTS = dict(STARTS, robot1=[-4.25, -2.0, .15], robot2=[.65, -6.2, math.pi/2])
CROSS_GOALS = {'robot1': 'shelf6', 'robot2': 'shelf2', 'robot3': 'shelf3'}
COLUMNS = (-2.4, 2.0, 6.4)
ROWS = (4.0, 0.0, -4.0)
SHELVES = {f'shelf{3*r+c+1}': (x, y) for r, y in enumerate(ROWS)
           for c, x in enumerate(COLUMNS)}
ZONES = {'A': (-6.4, -4.0), 'B': (-6.4, 0.0), 'C': (-6.4, 4.0)}


def mark(link, name, x, y, w, h, color, z=0.002):
    part = ET.SubElement(link, 'visual', name=name)
    ET.SubElement(part, 'pose').text = f'{x} {y} {z} 0 0 0'
    box = ET.SubElement(ET.SubElement(part, 'geometry'), 'box')
    ET.SubElement(box, 'size').text = f'{w} {h} 0.001'
    mat = ET.SubElement(part, 'material')
    for prop in ('ambient', 'diffuse'):
        ET.SubElement(mat, prop).text = color


def floor_signs(link):
    amber = '0.99 0.76 0.21 1'
    white = '0.90 0.95 0.97 1'
    for i, (x, y) in enumerate(SHELVES.values(), 1):
        # Broken edge stripes leave the junctions clear. Numbers face the GUI camera.
        for k, side in enumerate((-1, 1)):
            mark(link, f'edge_{i}_{k}', x - 0.1, y + side * 0.98, 2.55, 0.045, amber)
        mark(link, f'face_{i}', x - 0.72, y, 0.045, 0.76, white)
        digits = ['bc', 'abged', 'abgcd', 'fgbc', 'afgcd', 'afgecd', 'abc', 'abcdefg', 'abfgcd']
        segments = dict(a=(0, .26), b=(.14, .13), c=(.14, -.13), d=(0, -.26),
                        e=(-.14, -.13), f=(-.14, .13), g=(0, 0))
        for seg in digits[i-1]:
            dx, dy = segments[seg]
            w, h = (.28, .05) if dx == 0 else (.05, .24)
            mark(link, f'number_{i}_{seg}', x - 1.86 + dx, y + dy, w, h, white)


def static_layout(folder):
    tree = ET.parse(SHARE / 'worlds/warehouse_cross.world')
    world = tree.find('world')
    world.find('gui/camera/pose').text = '0 -13.7 18.5 0 0.96 1.5707963'
    floor = world.find("model[@name='warehouse_floor']")
    for size in floor.findall('.//geometry/box/size'):
        size.text = '20 16 0.1'
    walls = world.find("model[@name='warehouse_walls']")
    for wall in walls.findall('link'):
        name = wall.get('name')
        sign = 1 if name in ('north', 'east') else -1
        horizontal = name in ('north', 'south')
        x, y = (0, sign * 7.95) if horizontal else (sign * 9.95, 0)
        wall.find('pose').text = f'{x} {y} 0.6 0 0 0'
        for size in wall.findall('.//geometry/box/size'):
            size.text = '20 0.1 1.2' if horizontal else '0.1 15.8 1.2'
    for elem in list(world.findall('include')):
        if elem.findtext('uri') == 'model://warehouse_shelf':
            world.remove(elem)
    for name, (x, y) in SHELVES.items():
        elem = ET.SubElement(world, 'include')
        ET.SubElement(elem, 'uri').text = 'model://warehouse_shelf'
        ET.SubElement(elem, 'name').text = name
        ET.SubElement(elem, 'pose').text = f'{x} {y} 0 0 0 0'
    for zone, (x, y) in ZONES.items():
        world.find(f"model[@name='packing_{zone}']/pose").text = f'{x} {y} 0 0 0 0'
    lines = world.find("model[@name='aisle_markings']/link")
    lines.clear()
    lines.set('name', 'floor_signs')
    floor_signs(lines)
    (folder / 'worlds').mkdir(parents=True)
    shutil.copytree(SHARE / 'models/warehouse_shelf', folder / 'models/warehouse_shelf')
    ET.indent(tree)
    tree.write(folder / 'worlds/warehouse_cross.world', encoding='utf-8', xml_declaration=True)
    return tree


def sample_stock(seed, count='random'):
    rng = random.Random(seed)
    n = rng.randint(3, 7) if count == 'random' else int(count)
    if not 0 <= n <= len(SHELVES):
        raise ValueError('box_count 应为 0 至 9 或 random')
    stock = {}
    for shelf in rng.sample(sorted(SHELVES), n):
        x, y, z = cargo_position(SHELVES[shelf])
        # Keep all corners supported on the reachable middle deck.
        stock[shelf] = dict(x=x+rng.uniform(-.038, .012), y=y+rng.uniform(-.13, .13),
                            z=z+.003, yaw=rng.uniform(-.10, .10))
    return stock


def build(folder, seed='random', count='random', overhead=False, outfeed=False):
    actual_seed = secrets.randbits(32) if seed == 'random' else int(seed)
    stock = sample_stock(actual_seed, count)
    tree = copy.deepcopy(static_layout(folder / 'layout'))
    world = tree.find('world')
    for zone in ZONES:
        world.find(f"model[@name='packing_{zone}']").set('name', zone + '_deck')
    world.find("model[@name='warehouse_walls']").set('name', 'wall_warehouse')
    for shelf, row in stock.items():
        model = add_item(world, 'stock_' + shelf, 'box', [row[k] for k in ('x', 'y', 'z')],
                         SIZE, '1 0.27 0.02 1')
        model.find('pose').text = '{x} {y} {z} 0 0 {yaw}'.format(**row)
    for name, lib in [('warehouse_state', 'libgazebo_ros_state.so'),
                      ('warehouse_grasp', 'libwarehouse_grasp_plugin.so')]:
        plugin = ET.SubElement(world, 'plugin', name=name, filename=lib)
        ET.SubElement(ET.SubElement(plugin, 'ros'), 'namespace').text = '/warehouse_sim'
        if name == 'warehouse_state':
            ET.SubElement(plugin, 'update_rate').text = '20'
        else:
            ET.SubElement(plugin, 'robots').text = ','.join(STARTS)
    trace = ET.SubElement(world, 'plugin', name='warehouse_contact_trace',
                          filename='libwarehouse_contact_trace.so')
    ET.SubElement(trace, 'output').text = str(folder/'evaluation/contacts.tsv')
    if outfeed:
        ET.SubElement(world,'plugin',name='warehouse_outfeed',filename='libwarehouse_outfeed.so')
    if overhead:
        from course_warehouse.world import camera
        camera(world, 'overview', '0 0 18 0 1.5707963 1.5707963', '/warehouse/v2/overview',
               width=1024, height=896, rate=3)
    path = folder / 'warehouse_v2.world'
    ET.indent(tree)
    tree.write(path, encoding='utf-8', xml_declaration=True)
    (folder / 'evaluation').mkdir()
    (folder / 'evaluation/spawn.json').write_text(json.dumps(
        dict(seed=actual_seed, count=count, stock=stock), indent=2))
    return path, actual_seed
