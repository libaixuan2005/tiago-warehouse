"""从十字路口的 SDF 生成两种地图，分别用于底盘规划与激光匹配."""
import xml.etree.ElementTree as ET

from course_tiago.localization import features
from course_tiago.navigation import GridPlanner
from course_warehouse.traffic import plan_docking_route


def xyz(element):
    pose = list(map(float, element.findtext("pose", "0 0 0 0 0 0").split()))
    if any(pose[3:]):
        raise ValueError("当前仓库地图只支持与坐标轴对齐的箱体")
    return pose[:3]


def box_size(collision):
    return list(map(float, collision.findtext("geometry/box/size").split()))


def scan_boxes(frame, origin):
    """本车的扫描平面高约 9.5 cm，只保留与该平面相交的部件."""
    for collision in frame.findall("collision"):
        x, y, z = xyz(collision)
        dx, dy, dz = box_size(collision)
        if abs(origin[2] + z - 0.0945) <= dz / 2:
            yield [origin[0] + x, origin[1] + y, dx, dy]


class WarehouseMap:
    def __init__(self, share):
        world = ET.parse(share / "worlds/warehouse_cross.world").find("world")
        shelf = ET.parse(share / "models/warehouse_shelf/model.sdf").find("model/link")
        deck = "collision[@name='deck_collision']"
        size = box_size(shelf.find(deck))
        walls = []
        for wall in world.findall("model[@name='warehouse_walls']/link"):
            walls.append(xyz(wall)[:2] + box_size(wall.find("collision"))[:2])
        floor = world.find("model[@name='warehouse_floor']/link/collision")
        width, height, _ = box_size(floor)

        shelves, packing = {}, {}
        laser_boxes = walls.copy()
        for item in world.findall("include"):
            if item.findtext("uri") == "model://warehouse_shelf":
                shelves[item.findtext("name")] = xyz(item)[:2]
                laser_boxes.extend(scan_boxes(shelf, xyz(item)))
        for model in world.findall("model"):
            name = model.get("name")
            if name.startswith("packing_"):
                frame = model.find("link")
                if box_size(frame.find(deck)) != size:
                    raise ValueError(f"{name} 台面与货架尺寸不一致")
                packing[name.removeprefix("packing_")] = xyz(model)[:2]
                laser_boxes.extend(scan_boxes(frame, xyz(model)))

        self.cfg = {
            "bounds": [-width / 2, width / 2, -height / 2, height / 2],
            "robot_radius": 0.35, "grid_resolution": 0.08,
            "obstacles": walls, "tables": {**shelves, **packing}, "table_size": size,
            "shelves": shelves, "packing": packing,
        }
        self.planner = GridPlanner(self.cfg)
        # 激光看得穿桌腿之间的空隙，机器人不能穿过整张桌子。
        self.points = features(dict(self.cfg, obstacles=laser_boxes, tables={}))
        self.goals = {k: [x - 1.0, y, 0.0] for k, (x, y) in shelves.items()}
        self.goals.update({k: [x - 0.98, y, 0.0] for k, (x, y) in packing.items()})

    def route(self, start_xy, goal_xyz):
        # 复用 A* 和停靠规划，留出最后 35 cm 直线接近货架。
        path, _ = plan_docking_route(self.planner, start_xy, goal_xyz, self.cfg)
        return path
