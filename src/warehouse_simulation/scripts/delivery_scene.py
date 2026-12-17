"""生成单车或三车搬运任务专用的 Gazebo 场景."""
import math
import random
import xml.etree.ElementTree as ET

from course_warehouse.world import add_item

MODEL = 'stock_box'
SIZE = [0.06, 0.06, 0.08]
HEIGHT = 0.74
ROBOT_STARTS = {
    'robot1': [-2.2, 0.0, 0.0],
    'robot2': [0.6, -3.6, math.pi / 2],
    'robot3': [0.6, 3.6, -math.pi / 2],
}


def parse_orders(orders):
    """按输入顺序返回三个不同货架及各自的分拣台."""
    entries = orders.split(',')
    if len(entries) != len(ROBOT_STARTS):
        raise ValueError('三车演示需要三单，例如 shelf1:C,shelf2:A,shelf5:B')
    tasks = {}
    shelves = {f'shelf{i}' for i in range(1, 7)}
    for entry in entries:
        source, _, destination = entry.partition(':')
        source, destination = source.strip().lower(), destination.strip().upper()
        if source not in shelves or destination not in ('A', 'B', 'C'):
            raise ValueError(f'订单 {entry} 无效，请使用 shelf1 至 shelf6 和 A、B、C')
        if source in tasks or destination in tasks.values():
            raise ValueError('三单必须使用不同的货架和不同的分拣台')
        tasks[source] = destination
    return tasks


def cargo_position(xy):
    """返回货架或分拣台前方货位的箱体中心坐标."""
    x, y = xy
    return [x - 0.29, y, HEIGHT + SIZE[2] / 2]


def build_world(share, output_path, source, seed=None, overhead=False):
    """默认使用固定货位，视觉任务可指定随机种子或生成空架."""
    _build(share, output_path, {source: MODEL}, ('robot1',), seed, overhead)


def build_fleet_world(share, output_path, orders, seed='42', robots=ROBOT_STARTS,
                      overhead=False):
    """同一仓库放置三箱货物，由各自取货架的名称区分."""
    if seed in (None, 'empty'):
        raise ValueError('三车场景的 box_seed 应为整数或 random')
    stock = {source: 'stock_' + source for source in parse_orders(orders)}
    _build(share, output_path, stock, robots, seed, overhead)


def _build(share, output_path, stock, robots, seed, overhead=False):
    original = share / 'worlds/warehouse_cross.world'
    if output_path.resolve() == original.resolve():
        raise ValueError('搬运场景不能覆盖原地图')
    tree = ET.parse(original)
    world = tree.find('world')
    shelves = {
        item.findtext('name'): item.findtext('pose')
        for item in world.findall('include')
        if item.findtext('uri') == 'model://warehouse_shelf'
    }

    # 只调整副本的实体名，让已有抓取插件的接触统计也覆盖分拣台和墙。
    for model in world.findall('model'):
        name = model.get('name')
        if name in ('packing_A', 'packing_B', 'packing_C'):
            model.set('name', name[-1] + '_deck')
        elif name == 'warehouse_walls':
            model.set('name', 'wall_warehouse')

    rng = None
    if seed not in (None, 'empty'):
        try:
            rng = random.Random(None if seed == 'random' else int(seed))
        except ValueError as exc:
            raise ValueError('box_seed 应为整数或 random，单车视觉演示还可使用 empty') from exc
    for source, model_name in stock.items():
        if source not in shelves:
            raise ValueError(f"无效货架 {source}，可选 {', '.join(shelves)}")
        if seed == 'empty':
            continue
        position = cargo_position(map(float, shelves[source].split()[:2]))
        if rng is not None:
            # 只在夹爪可达范围内扰动箱子。生成结果仅写进 Gazebo 世界。
            position[0] += rng.uniform(-0.038, 0.012)
            position[1] += rng.uniform(-0.12, 0.12)
        position[2] += 0.003  # 避免初始碰撞重叠，重力会使纸箱落到台面上。
        add_item(world, model_name, 'box', position, SIZE, '1 0.27 0.02 1')
    state = ET.SubElement(world, 'plugin', name='warehouse_state',
                          filename='libgazebo_ros_state.so')
    ET.SubElement(state, 'update_rate').text = '20'
    grasp = ET.SubElement(world, 'plugin', name='warehouse_grasp',
                          filename='libwarehouse_grasp_plugin.so')
    ET.SubElement(grasp, 'robots').text = ','.join(robots)
    for plugin in (state, grasp):
        ET.SubElement(ET.SubElement(plugin, 'ros'), 'namespace').text = '/warehouse_sim'

    if overhead:
        world.append(ET.fromstring('''
          <model name="overhead_camera">
            <static>true</static><pose>0 0 13 0 1.5707963 0</pose>
            <link name="camera">
              <sensor name="overhead" type="camera">
                <always_on>true</always_on><update_rate>8</update_rate>
                <camera><horizontal_fov>1.16</horizontal_fov>
                  <image><width>960</width><height>720</height><format>R8G8B8</format></image>
                  <clip><near>0.1</near><far>25</far></clip>
                </camera>
                <plugin name="overhead_ros" filename="libgazebo_ros_camera.so">
                  <ros><namespace>/warehouse_video</namespace></ros>
                  <camera_name>overhead</camera_name>
                </plugin>
              </sensor>
            </link>
          </model>
        '''))
    ET.indent(tree)
    tree.write(output_path, encoding='utf-8', xml_declaration=True)
