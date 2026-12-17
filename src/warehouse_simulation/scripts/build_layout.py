#!/usr/bin/env python3
"""从第五课的 warehouse.world 生成六货架场景，可选带停车线和地面信号灯."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


# 单位为米。每一列按北、南顺序编号，第一列的坐标从上节的 shelf1 读取。
OTHER_COLUMNS = [-0.8, 4.4]
# 每个分拣台的中心位置和识别色（RGBA）。
PACKING = {
    "A": (-3.6, -2.4, "0.97 0.57 0.06 1"),
    "B": (-3.6,  0.0, "0.02 0.74 0.72 1"),
    "C": (-3.6,  2.4, "0.63 0.32 0.91 1"),
}


def add_shelf(world, number, x, y):
    """同一份货架模型，实例的名字和位置各不相同."""
    shelf = ET.SubElement(world, "include")
    ET.SubElement(shelf, "uri").text = "model://warehouse_shelf"
    ET.SubElement(shelf, "name").text = f"shelf{number}"
    ET.SubElement(shelf, "pose").text = f"{x:g} {y:g} 0 0 0 0"


def box(link, name, center, size, color, *, solid=True):
    """实体有碰撞和外观。色块、字母和地面标线仅用于显示."""
    kinds = ("collision", "visual") if solid else ("visual",)
    for kind in kinds:
        part = ET.SubElement(link, kind, name=f"{name}_{kind}")
        ET.SubElement(part, "pose").text = " ".join(f"{n:g}" for n in center) + " 0 0 0"
        shape = ET.SubElement(ET.SubElement(part, "geometry"), "box")
        ET.SubElement(shape, "size").text = " ".join(f"{n:g}" for n in size)
        if kind == "visual":
            material = ET.SubElement(part, "material")
            ET.SubElement(material, "ambient").text = color
            ET.SubElement(material, "diffuse").text = color


def static_link(world, name, x, y):
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{x:g} {y:g} 0 0 0 0"
    return ET.SubElement(model, "link", name="frame")


def add_station(world, zone, x, y, color):
    table = static_link(world, "packing_" + zone, x, y)
    # 与货架取货面等高，0.72 + 0.04 / 2 = 0.74 m。
    box(table, "deck", (0, 0, 0.72), (1, 0.8, 0.04), "0.17 0.23 0.30 1")
    for i, (dx, dy) in enumerate([(-.46, -.36), (-.46, .36), (.46, -.36), (.46, .36)]):
        box(table, f"leg{i}", (dx, dy, .35), (.04, .04, .70), "0.13 0.25 0.36 1")
    # 左侧为投放区，右侧为字母标识。标记不会改变桌面物理高度。
    box(table, "pad", (-.29, 0, .7405), (.34, .72, .001), color, solid=False)
    box(table, "trim", (0, -.401, .72), (1, .002, .039), color, solid=False)
    letters = {"A": ["010", "101", "111", "101", "101"],
               "B": ["110", "101", "110", "101", "110"],
               "C": ["111", "100", "100", "100", "111"]}
    for row, line in enumerate(letters[zone]):
        for col, pixel in enumerate(line):
            if pixel == "1":
                pos = (.20 + (col-1)*.11, (2-row)*.11, .7405)
                box(table, f"letter_{row}_{col}", pos, (.11, .11, .001), color, solid=False)


def lamp(link, name, x, y, z, radius, color):
    """薄圆盘只用于显示，发光材质使灯色在阴影下依然清晰."""
    visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(visual, "pose").text = f"{x:g} {y:g} {z:g} 0 0 0"
    ET.SubElement(visual, "cast_shadows").text = "false"
    cylinder = ET.SubElement(ET.SubElement(visual, "geometry"), "cylinder")
    ET.SubElement(cylinder, "radius").text = str(radius)
    ET.SubElement(cylinder, "length").text = "0.004"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "0 0 0 1"
    ET.SubElement(material, "diffuse").text = "0 0 0 1"
    ET.SubElement(material, "emissive").text = color


def add_signals(world, west, east, half_height):
    """四条停车线位于路口外 18 cm。每个方向的一对绿灯一起升降."""
    center_x = (west + east) / 2
    stop_x = (west - 0.18, east + 0.18)
    stop_y = half_height + 0.18
    white = "0.97 0.97 0.97 1"
    fixed = static_link(world, "stop_lines_and_red_lights", 0, 0)
    for side, x in zip(("west", "east"), stop_x):
        box(fixed, f"stop_{side}", (x, 0, 0.001), (0.09, 2 * half_height - 0.24, 0.002),
            white, solid=False)
    for side, y in (("south", -stop_y), ("north", stop_y)):
        box(fixed, f"stop_{side}", (center_x, y, 0.001), (east - west - 0.24, 0.09, 0.002),
            white, solid=False)

    # 灯位在各入口的右前方，等待的车不会遮住灯面。
    positions = {
        "signal_ew": [("west", west + 0.16, -0.83), ("east", east - 0.16, 0.83)],
        "signal_ns": [("south", center_x + 0.44, -half_height + 0.16),
                      ("north", center_x - 0.44, half_height - 0.16)],
    }
    for axis, pair in positions.items():
        # 原点 z=-1 时藏在地板下，z=0 时绿色圆盘正好盖住固定红灯。
        model = ET.SubElement(world, "model", name=axis)
        ET.SubElement(model, "static").text = "false"
        ET.SubElement(model, "pose").text = "0 0 -1 0 0 0"
        moving = ET.SubElement(model, "link", name="lights")
        ET.SubElement(moving, "gravity").text = "false"
        for side, x, y in pair:
            lamp(fixed, f"rim_{side}", x, y, 0.003, 0.27, "0.04 0.06 0.08 1")
            lamp(fixed, f"red_{side}", x, y, 0.008, 0.21, "1 0.025 0.035 1")
            lamp(moving, f"green_{side}", x, y, 0.013, 0.22, "0.02 1 0.25 1")

    plugin = ET.SubElement(
        world, "plugin", name="warehouse_state", filename="libgazebo_ros_state.so")
    ET.SubElement(ET.SubElement(plugin, "ros"), "namespace").text = "/warehouse_sim"
    ET.SubElement(plugin, "update_rate").text = "20"
    camera = world.find("gui/camera/pose")
    if camera is not None:
        camera.text = f"{center_x:g} -4.5 13 0 1.2376 1.5708"


def add_crossroad(world, x1, y1, signals=False):
    """在 3、4 号和 1、2 号货架之间接出南北通道."""
    # 货架的 X、Y 半尺寸为 0.5、0.4 米。线中心向通道内缩 3 厘米。
    west_edge = OTHER_COLUMNS[0] + 0.5
    east_edge = x1 - 0.5
    half_height = y1 - 0.4
    left = west_edge + 0.03
    right = east_edge - 0.03
    half_main = half_height - 0.03
    west, east = -2.3, 5.3
    branch_end = 3.7
    if not (west < left < right < east and 0 < half_main < branch_end):
        raise ValueError("货架位置无法形成十字路口，请检查货架间距和通道端点。")

    lines = static_link(world, "aisle_markings", 0, 0)
    color = "0.92 0.78 0.37 1"
    for side, sign in (("north", 1), ("south", -1)):
        # 东西边线在路口断开，分别画出西段和东段。
        for end, start_x, end_x in (("west", west, left), ("east", right, east)):
            center = ((start_x + end_x) / 2, sign * half_main, 0.0005)
            size = (end_x - start_x, 0.04, 0.001)
            box(lines, f"{side}_{end}", center, size, color, solid=False)

        # 从断口两侧接出南北边线，路口中心保持畅通。
        for edge, x in (("left", left), ("right", right)):
            center = (x, sign * (half_main + branch_end) / 2, 0.0005)
            size = (0.04, branch_end - half_main, 0.001)
            box(lines, f"{side}_{edge}", center, size, color, solid=False)

    if signals:
        add_signals(world, west_edge, east_edge, half_height)


def build(package, signals=False):
    source = package / "worlds/warehouse.world"
    filename = "warehouse_signals.world" if signals else "warehouse_cross.world"
    output = package / "worlds" / filename
    if not (package / "models/warehouse_shelf/model.sdf").is_file():
        raise SystemExit("未找到第五课的货架。请从 warehouse_simulation 包目录运行。")
    if output.exists():
        raise SystemExit(f"{output} 已存在。请先另存上一版，再生成新版本。")
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(source, parser)
    world = tree.getroot().find("world")
    shelves = [e for e in world.findall("include")
               if e.findtext("uri") == "model://warehouse_shelf"]
    if len(shelves) != 1 or shelves[0].findtext("name") != "shelf1":
        raise SystemExit("请用第五课只包含一个 shelf1 的 warehouse.world 作为底图。")
    x1, y1, z, roll, pitch, yaw = map(float, shelves[0].findtext("pose").split())
    if y1 <= 0 or any((z, roll, pitch, yaw)):
        raise SystemExit("本节要求 shelf1 位于北侧、落在地面且朝向角为零。")

    world.append(ET.Comment(" 南北镜像。保留原始 shelf1，再添加五个货架。 "))
    add_shelf(world, 2, x1, -y1)
    for n, x in enumerate(OTHER_COLUMNS):
        add_shelf(world, 3 + 2*n, x, y1)
        add_shelf(world, 4 + 2*n, x, -y1)
    for zone, (x, y, color) in PACKING.items():
        add_station(world, zone, x, y, color)

    add_crossroad(world, x1, y1, signals)
    ET.indent(tree, space="  ")
    with output.open("xb") as f:
        tree.write(f, encoding="utf-8", xml_declaration=True)
    print(f"生成完成，6 个货架、3 个分拣台。文件在 {output}")


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("--signals", action="store_true", help="生成带停车线和红绿灯的 warehouse_signals.world")
    build(Path.cwd(), signals=args.parse_args().signals)
