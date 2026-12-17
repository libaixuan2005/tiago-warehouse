#!/usr/bin/env python3
"""单台 TIAGo 的视觉取箱、固定货位取箱及分拣台放置验收."""
import copy
import json
import math
import os
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from course_tiago.manipulation import box
from course_warehouse.description import HOME
from course_warehouse.io import FleetIO
from course_warehouse.manipulation import WarehouseArm, static_boxes
from gazebo_msgs.srv import GetEntityState
from moveit_msgs.msg import (
    AllowedCollisionEntry, AttachedCollisionObject, CollisionObject, PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import SetBool

from box_vision import locate, NoTarget
from delivery_scene import cargo_position, HEIGHT, MODEL, SIZE
from warehouse_map import WarehouseMap


class DeliveryArm(WarehouseArm):
    def __init__(self, io, cfg, peers):
        super().__init__(io, cfg, peers)
        self.released_items = {}

    def retreat_after_release(self, item, goal, event):
        self.io.wait(lambda: self.grasp_state == "released", 5, "确认释放后更新规划场景")
        detached = AttachedCollisionObject(link_name="gripper_link")
        detached.object.id = item["id"]
        detached.object.operation = CollisionObject.REMOVE
        self.apply(attached=[detached])
        removed = CollisionObject(id=item["id"], operation=CollisionObject.REMOVE)
        removed.header.frame_id = "course_map"
        self.apply([removed])
        size = [d + 0.01 for d in self.cfg["item_dimensions"][item["class"]]]
        released = box(item["id"], goal, size)
        released.pose.orientation.w = 1.0
        self.apply([released])
        self.released_items[item["id"]] = (list(goal), size)
        self.check_released_object(item["id"], goal, event)
        time.sleep(0.7)
        event("CLEAR_RELEASED_OBJECT")
        self.approach_path(self.target((goal[0], goal[1], goal[2] + 0.38)), event)
        time.sleep(0.8)
        self.retract_and_stow(event)
        self.check_released_object(item["id"], goal, event)

    def check_released_object(self, object_id, goal, event):
        request = GetPlanningScene.Request()
        request.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                         PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        scene = self.io.call(GetPlanningScene, "/get_planning_scene", request).scene
        attached = [a.object.id for a in scene.robot_state.attached_collision_objects]
        matches = [o for o in scene.world.collision_objects if o.id == object_id]
        if object_id in attached or len(matches) != 1:
            raise RuntimeError(f"释放后的规划场景不一致：{object_id}，附着 {attached}")
        obj = matches[0]
        if not obj.header.frame_id or len(obj.primitive_poses) != 1:
            raise RuntimeError(f"释放对象的参考系或几何无效：{obj.header.frame_id}")
        from course_tiago.ros_io import frame
        root = self.io.transform("course_map", obj.header.frame_id)
        pose = root * frame(obj.pose.position, obj.pose.orientation)
        primitive = obj.primitive_poses[0]
        center = pose * frame(primitive.position, primitive.orientation)
        xyz = list(center.p)
        # The planning service and latest laser TF arrive at different times.
        # Permit centimetre-scale localization jitter while rejecting stale
        # base-relative cartons displaced across stations.
        if math.dist(xyz, goal) > 0.01:
            raise RuntimeError(f"释放对象在规划场景中的落点错误：{xyz}")
        event("RELEASE_SCENE_VERIFIED", object=object_id, frame="course_map",
              planning_frame=obj.header.frame_id, position=[round(value, 4) for value in xyz],
              attached=attached)

    def log_blocked_state(self, event):
        request = GetPlanningScene.Request()
        request.components.components = (PlanningSceneComponents.ROBOT_STATE |
                                         PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        state = self.io.call(GetPlanningScene, "/get_planning_scene", request).scene.robot_state
        state.joint_state = self.io.joints
        check = GetStateValidity.Request(robot_state=state, group_name="arm_torso")
        validity = self.io.call(GetStateValidity, "/check_state_validity", check)
        contacts = sorted({tuple(sorted((c.contact_body_1, c.contact_body_2)))
                           for c in validity.contacts})
        event("LIFT_STATE", valid=validity.valid, contacts=contacts)

    def lift_from_support(self, item, target, event):
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        matrix = self.io.call(GetPlanningScene, "/get_planning_scene", request)
        original = matrix.scene.allowed_collision_matrix
        lift_matrix = copy.deepcopy(original)
        # A box resting on its shelf begins in contact with that single surface.
        # All wrist, finger, shelf and other payload collision checks remain active.
        a, b = item["id"], item["support"]
        for name in (a, b):
            if name not in lift_matrix.entry_names:
                lift_matrix.entry_names.append(name)
                for row in lift_matrix.entry_values:
                    row.enabled.append(False)
                lift_matrix.entry_values.append(
                    AllowedCollisionEntry(enabled=[False] * len(lift_matrix.entry_names)))
        i, j = lift_matrix.entry_names.index(a), lift_matrix.entry_names.index(b)
        lift_matrix.entry_values[i].enabled[j] = True
        lift_matrix.entry_values[j].enabled[i] = True
        self.apply(allowed=lift_matrix)
        try:
            # Table contact is permitted only on the short, vertical extraction.
            self.cartesian(target)
        except RuntimeError:
            if os.getenv("WAREHOUSE_GRASP_DIAGNOSTICS") == "1":
                self.log_blocked_state(event)
            raise
        finally:
            self.apply(allowed=original)

    def pick(self, item, inventory, event, evaluator):
        x, y, z = item["position"]
        dimensions = self.cfg["item_dimensions"][item["class"]]
        self.gripper(0.09)
        self.sync_scene(inventory)
        candidates = ((0.20, math.pi / 2), (0.20, 0.0),
                      (0.188, -math.pi / 2), (0.212, math.pi))
        for attempt, (clearance, yaw) in enumerate(candidates, 1):
            event("PREGRASP", attempt=attempt, yaw_rad=round(yaw, 3))
            try:
                self.move(self.target((x, y, z + 0.35), yaw=yaw))
                event("APPROACH", attempt=attempt, clearance_m=clearance)
                self.approach_path(self.target((x, y, z + clearance), yaw=yaw), event)
            except RuntimeError as exc:
                if self.grasp_state != "released" or attempt == len(candidates):
                    raise
                event("APPROACH_RETRY", attempt=attempt, reason=str(exc))
                continue
            pose = self.io.transform("course_map", "gripper_link")
            event("CLOSE_GRIPPER", attempt=attempt,
                  gripper_xyz=[round(value, 4) for value in pose.p])
            if os.getenv("WAREHOUSE_GRASP_DIAGNOSTICS") == "1":
                evaluator.inspect_grasp(self.io, item["id"], event, "before_close")
                joints = dict(zip(self.io.joints.name, self.io.joints.position))
                selected = {k: round(v, 5) for k, v in joints.items()
                            if k.startswith(("arm_", "torso_", "gripper_"))}
                event("GRASP_JOINTS", joints=selected)
            self.io.call(SetBool, "/grasp", SetBool.Request(data=True))
            self.gripper(max(0.04, dimensions[0] - 0.002))
            try:
                self.io.wait(lambda: self.grasp_state != "released", 4,
                             "finite-distance grasp constraint")
            except RuntimeError:
                if self.grasp_state != "released":
                    raise
                if os.getenv("WAREHOUSE_GRASP_DIAGNOSTICS") == "1":
                    evaluator.inspect_grasp(self.io, item["id"], event, "after_close")
                self.io.call(SetBool, "/grasp", SetBool.Request(data=False))
                self.gripper(0.09)
                phase = "GRASP_RETRY" if attempt < len(candidates) else "GRASP_EXHAUSTED"
                event(phase, attempt=attempt)
            else:
                break
        else:
            raise RuntimeError("视觉目标的候选姿态均未建立附着")

        if self.grasp_state != item["id"]:
            raise RuntimeError(f"抓取物体不符：{self.grasp_state}")
        event("PAYLOAD_ATTACHED", grasped_model=self.grasp_state)
        initial = evaluator.pose(self.io, item["id"])[2]
        self.attach_for_planning(item["id"], item["position"], dimensions)
        event("LIFT")
        self.lift_from_support(item, self.target((x, y, z + 0.32), yaw=yaw), event)
        time.sleep(0.8)
        lift = evaluator.pose(self.io, item["id"])[2] - initial
        if lift < 0.05:
            raise RuntimeError(f"实际抬升不足：{lift:.3f} m")
        event("CARRY", lift_m=lift)
        carry = self.move_to_carry(event)
        return {"grasped_model": item["id"], "lift_m": lift, "carry": carry}

    def sync_scene(self, inventory, attached=None):
        # 复用货架和分拣台模型。旧仓库的外墙尺寸不同，换成本场景的围墙。
        obstacles = []
        for name, pos, size in static_boxes(self.cfg):
            if name.startswith("wall_"):
                continue
            if "_post_" in name:
                size = (size[0] + 0.05, size[1] + 0.05, size[2])
            obstacles.append(box(name, pos, size))
            if name.endswith("_deck"):
                # 给腕部和前臂留出绕开桌沿的空间。货位在桌沿内侧 21 cm，
                # 此保护区域只伸入桌面 8 cm，不妨碍夹爪垂直取放。
                x, y, z = pos
                edge = (x - size[0] / 2, y, z)
                obstacles.append(box(name + "_edge", edge, (0.16, size[1] + 0.10, 0.22)))
        for i, (x, y, dx, dy) in enumerate(self.cfg["obstacles"]):
            obstacles.append(box(f"wall_{i}", (x, y, 0.60), (dx, dy, 1.20)))
        for item in inventory:
            if item["id"] != attached:
                obstacles.append(box(item["id"], item["position"], SIZE))
        # MoveIt's root is base_footprint. Reproject delivered cartons from the
        # fixed map after each drive, just as we already do for shelves and walls.
        for name, (position, size) in self.released_items.copy().items():
            if name != attached:
                released = box(name, position, size)
                released.pose.orientation.w = 1.0
                obstacles.append(released)
        self.apply(obstacles)


class Score:
    # Gazebo 真值只用于验收抬升和放置，不能提供或修正抓取目标。
    @staticmethod
    def pose(io, model):
        req = GetEntityState.Request(name=model, reference_frame="world")
        response = io.call(GetEntityState, "/warehouse_sim/get_entity_state", req)
        if not response.success:
            raise RuntimeError(f"无法核实 {model} 位置")
        pos = response.state.pose.position
        return [pos.x, pos.y, pos.z]

    @classmethod
    def inspect_grasp(cls, io, model, event, when):
        names = [model, io.robot]
        names.extend(f"{io.robot}::{name}" for name in (
            "gripper_link", "gripper_left_finger_link", "gripper_right_finger_link"))
        poses = {}
        for name in names:
            try:
                poses[name] = [round(q, 4) for q in cls.pose(io, name)]
            except RuntimeError:
                continue
        event("GRASP_DIAGNOSTICS", when=when, world=poses)

    @staticmethod
    def check(actual, goal):
        error = math.dist(actual[:2], goal[:2])
        if not (error < 0.08 and abs(actual[2] - goal[2]) < 0.035):
            raise RuntimeError(f"纸箱未落在指定区域，实测 {actual}")
        return error


class Delivery:
    def __init__(self, io, assignment=None):
        self.io = io
        if assignment is None:
            self.source = io.declare_parameter("source", "shelf3").value
            self.destination = io.declare_parameter("destination", "B").value
            self.vision = io.declare_parameter("vision", False).value
            self.run_dir = Path(io.declare_parameter("run_dir", "").value)
            self.model = MODEL
            topics = "/warehouse"
            goal_topic = topics + "/delivery_goal"
        else:
            self.source, self.destination, self.run_dir = assignment
            self.vision = True
            self.model = "stock_" + self.source
            topics = f"/warehouse/{io.robot}"
            goal_topic = topics + "/goal"
        self.nav_topic = topics + "/navigation"
        self.cfg = WarehouseMap(Path(get_package_share_directory("warehouse_simulation"))).cfg
        self.cfg.update(table_height=HEIGHT, item_dimensions={"box": SIZE})
        if self.source not in self.cfg["shelves"] or self.destination not in self.cfg["packing"]:
            raise ValueError("请指定有效的货架和分拣台")
        self.arm = DeliveryArm(io, self.cfg, {})
        self.goal = io.create_publisher(String, goal_topic, 1)
        self.status = io.create_publisher(String, topics + "/delivery", 10)
        self.navigation = ""
        self.phase = "INITIALIZING"
        self.contacts = None
        io.create_subscription(String, "/warehouse_sim/contact_metrics", self.on_contacts, 10)
        io.create_subscription(String, self.nav_topic, self.on_status, 10)

    def on_contacts(self, message):
        # 此插件统计机器人与货架等指定模型的接触，独立于纸箱落点验收。
        count = json.loads(message.data)["static_obstacle_collision_events"]
        if count > (self.contacts or 0):
            text = f"CONTACT phase={self.phase} static_contacts={count}"
            self.io.get_logger().warning(text)
            self.status.publish(String(data=text))
        self.contacts = count

    def on_status(self, message):
        self.navigation = message.data

    def event(self, phase, **fields):
        self.phase = phase
        details = " ".join(f"{key}={value}" for key, value in fields.items())
        text = f"{phase} {details}".strip()
        self.io.get_logger().info(text)
        self.status.publish(String(data=text))

    def drive(self, station, carrying=False, path=None):
        self.event("DRIVE", target=station)
        self.navigation = ""
        command = station if path is None else json.dumps({"station": station, "path": path})
        self.goal.publish(String(data=command))

        def finished():
            phase, *args = self.navigation.split() or [""]
            if carrying and self.arm.grasp_state != self.model:
                raise RuntimeError("途中失去纸箱")
            if phase in ("FAILED", "IDLE"):
                raise RuntimeError(f"导航中断 {self.navigation}")
            return phase == "ARRIVED" and args[:1] == [station]

        self.io.wait(finished, 300, f"到达 {station}")
        self.io.wait(lambda: self.io.buffer.can_transform(
            "course_map", "gripper_link", rclpy.time.Time()), 10, "夹爪坐标变换")

    def prepare(self):
        self.event("INITIALIZING")
        self.io.wait(lambda: self.io.joints is not None and self.goal.get_subscription_count()
                     and self.io.count_publishers(self.nav_topic), 60, "导航及关节状态")
        self.io.wait(lambda: self.io.count_publishers(f"/{self.io.robot}/grasp_state"),
                     30, "Gazebo 抓取插件")
        scene = self.io.create_client(
            ApplyPlanningScene, f"/{self.io.robot}/apply_planning_scene")
        if not scene.wait_for_service(timeout_sec=60):
            raise RuntimeError("MoveIt 未就绪")
        names = [f"arm_{i}_joint" for i in range(1, 8)]
        positions = dict(zip(self.io.joints.name, self.io.joints.position))
        if any(abs(positions.get(k, 100) - v) > 0.03 for k, v in zip(names, HOME)):
            self.arm.trajectory("arm_controller", names, HOME, 4.0)
        if abs(positions.get("torso_lift_joint", 0.0) - 0.15) > 0.01:
            self.arm.trajectory("torso_controller", ["torso_lift_joint"], [0.15])

    def run(self):
        self.prepare()
        shelf = self.cfg["shelves"][self.source]
        goal = cargo_position(self.cfg["packing"][self.destination])
        self.drive(self.source)
        if self.vision:
            self.event("OBSERVE", shelf=self.source, output=str(self.run_dir))
            try:
                observation = locate(self.io, shelf, self.run_dir)
            except NoTarget as exc:
                self.io.stop()
                self.event("NO_TARGET", reason=str(exc))
                return
            target = observation["position"]
            self.event("BOX_LOCATED", frames=observation["frames"], device=observation["device"],
                       confidence=round(observation["confidence"], 3),
                       xyz=[round(x, 4) for x in target])
        else:
            target = cargo_position(shelf)
        item = {"id": self.model, "class": "box", "position": target,
                "support": self.source + "_deck"}
        self.event("PICK", shelf=self.source)
        receipt = self.arm.pick(item, [item], self.event, Score)
        if receipt["grasped_model"] != self.model:
            raise RuntimeError("抓取物体不符")
        self.drive(self.destination, carrying=True)
        self.event("PLACE", station=self.destination)
        self.arm.place(item, goal, [item], self.event)
        self.io.wait(lambda: self.arm.grasp_state == "released", 5, "确认夹爪释放")
        actual = Score.pose(self.io, self.model)
        error = Score.check(actual, goal)
        self.event("DELIVERED", station=self.destination, lift_m=round(receipt["lift_m"], 3),
                   error_m=round(error, 3), position=[round(x, 3) for x in actual],
                   static_contacts=self.contacts)


def main():
    # Ctrl+C 由 Python 处理，先让后台线程停车并释放客户端，最后关闭 ROS。
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    io = FleetIO("robot1", "delivery")
    try:
        task = Delivery(io)
        try:
            task.run()
        except Exception as exc:
            if not rclpy.ok():
                return
            task.goal.publish(String(data="stop"))
            io.stop()
            task.event("FAILED", reason=str(exc))
            time.sleep(0.25)
            raise
    except KeyboardInterrupt:
        pass
    finally:
        io.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
