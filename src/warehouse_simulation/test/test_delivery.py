"""验证装载途中掉落、导航失败和纸箱落点的判定."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import PyKDL as kdl
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    AllowedCollisionEntry, AllowedCollisionMatrix, AttachedCollisionObject,
    CollisionObject, PlanningScene,
)
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from delivery import Delivery, DeliveryArm, NoTarget, Score  # noqa: E402
from delivery_scene import MODEL  # noqa: E402


class DeliveryTest(unittest.TestCase):
    def vision_task(self):
        task = Mock(vision=True, source="shelf3", destination="B", model=MODEL)
        task.cfg = {"shelves": {"shelf3": [-0.8, 1.8]}, "packing": {"B": [-3.6, 0.0]}}
        return task

    @patch("delivery.locate", side_effect=NoTarget("无目标"))
    def test_no_blind_pick(self, locate):
        task = self.vision_task()
        Delivery.run(task)
        locate.assert_called_once()
        task.io.stop.assert_called_once()
        task.arm.pick.assert_not_called()
        task.drive.assert_called_once_with("shelf3")
        self.assertEqual(task.event.call_args.args[0], "NO_TARGET")

    @patch("delivery.locate")
    def test_arm_uses_visual_position(self, locate):
        task = self.vision_task()
        target = [-1.105, 1.707, 0.78]
        locate.return_value = dict(position=target, device="cpu", frames=4, confidence=0.9)
        task.arm.pick.return_value = dict(grasped_model=MODEL, lift_m=0.12)
        with patch("delivery.Score.pose", return_value=[-3.89, 0.0, 0.78]):
            Delivery.run(task)
        self.assertEqual(task.arm.pick.call_args.args[0]["position"], target)
        self.assertEqual(task.event.call_args.args[0], "DELIVERED")

    def test_contact_phase(self):
        task = Mock(contacts=None, phase="LIFT")
        for count in [0, 0, 1, 1]:
            msg = String(data='{"static_obstacle_collision_events": %d}' % count)
            Delivery.on_contacts(task, msg)
        task.status.publish.assert_called_once()
        self.assertIn("phase=LIFT", task.status.publish.call_args.args[0].data)
        self.assertEqual(task.contacts, 1)

    def test_placement(self):
        goal = [-3.89, 0.0, 0.78]
        self.assertAlmostEqual(Score.check([-3.86, 0.04, 0.78], goal), 0.05)
        for bad in ([-3.89, 0.0, 0.04], [-3.50, 0.0, 0.78], [-3.89, 0.0, 1.1]):
            with self.assertRaises(RuntimeError):
                Score.check(bad, goal)

    def test_require_correct_arrival(self):
        task = Mock(model=MODEL)
        task.arm.grasp_state = MODEL

        Delivery.drive(task, "B", carrying=True)
        check = task.io.wait.call_args_list[0].args[0]
        task.navigation = "ARRIVED shelf3"
        self.assertFalse(check())
        task.navigation = "ARRIVED B"
        self.assertTrue(check())
        task.navigation = "FAILED B"
        with self.assertRaises(RuntimeError):
            check()
        task.navigation = "MOVING B"
        task.arm.grasp_state = "released"
        with self.assertRaises(RuntimeError):
            check()

    def test_unattached_grasp_reopens_and_retries_before_lifting(self):
        arm = Mock(grasp_state="released")
        arm.cfg = {"item_dimensions": {"box": [0.06, 0.06, 0.08]}}
        arm.io.transform.return_value.p = (1.7, -1.8, 0.98)
        attempts = []

        def wait(predicate, timeout, description):
            attempts.append(description)
            if len(attempts) == 1:
                raise RuntimeError("Timeout waiting for finite-distance grasp constraint")
            arm.grasp_state = "stock_shelf2"
            self.assertTrue(predicate())

        arm.io.wait.side_effect = wait
        item = dict(id="stock_shelf2", position=[1.7, -1.8, 0.78])
        item["class"] = "box"
        score = Mock()
        score.pose.side_effect = ([1.7, -1.8, 0.78], [1.7, -1.8, 0.9])
        event = Mock()
        with patch("delivery.time.sleep"):
            receipt = DeliveryArm.pick(arm, item, [item], event, score)
        self.assertEqual(receipt["grasped_model"], item["id"])
        self.assertAlmostEqual(receipt["lift_m"], 0.12)
        self.assertEqual([c.args[2].data for c in arm.io.call.call_args_list],
                         [True, False, True])
        self.assertLess(
            [call.args[0] for call in event.call_args_list].index("GRASP_RETRY"),
            [call.args[0] for call in event.call_args_list].index("LIFT"))

    def test_support_contact_permission_is_restored_on_lift_error(self):
        arm = Mock()
        original = AllowedCollisionMatrix(
            entry_names=["other"], entry_values=[AllowedCollisionEntry(enabled=[False])])
        arm.io.call.return_value.scene.allowed_collision_matrix = original
        arm.cartesian.side_effect = RuntimeError("No complete vertical path")
        with self.assertRaisesRegex(RuntimeError, "No complete"):
            DeliveryArm.lift_from_support(
                arm, {"id": "stock_shelf2", "support": "shelf2_deck"}, Mock(), Mock())
        first, last = [c.kwargs["allowed"] for c in arm.apply.call_args_list]
        self.assertEqual(first.entry_names, ["other", "stock_shelf2", "shelf2_deck"])
        self.assertEqual(list(first.entry_values[1].enabled), [False, False, True])
        self.assertEqual(list(first.entry_values[2].enabled), [False, True, False])
        self.assertEqual(last, original)

    def test_release_replaces_old_geometry_before_retreat(self):
        arm = Mock(grasp_state="released")
        arm.released_items = {}
        arm.cfg = {"item_dimensions": {"box": [0.06, 0.06, 0.08]}}
        item = {"id": "stock_shelf1", "class": "box"}
        goal = [-3.89, 2.4, 0.78]
        order = Mock()
        order.attach_mock(arm.apply, "apply")
        order.attach_mock(arm.check_released_object, "check")
        order.attach_mock(arm.approach_path, "retreat")
        order.attach_mock(arm.retract_and_stow, "stow")
        event = Mock()

        with patch("delivery.time.sleep"):
            DeliveryArm.retreat_after_release(arm, item, goal, event)

        self.assertEqual([call[0] for call in order.mock_calls],
                         ["apply", "apply", "apply", "check", "retreat", "stow", "check"])
        detached = arm.apply.call_args_list[0].kwargs["attached"][0]
        removed = arm.apply.call_args_list[1].args[0][0]
        added = arm.apply.call_args_list[2].args[0][0]
        self.assertEqual(detached.object.id, item["id"])
        self.assertEqual(detached.object.operation, CollisionObject.REMOVE)
        self.assertEqual(removed.id, item["id"])
        self.assertEqual(removed.operation, CollisionObject.REMOVE)
        self.assertEqual(added.id, item["id"])
        self.assertEqual(added.operation, CollisionObject.ADD)
        self.assertEqual(added.header.frame_id, "course_map")
        self.assertEqual(added.pose.orientation.w, 1.0)
        for dimension, expected in zip(added.primitives[0].dimensions, [0.07, 0.07, 0.09]):
            self.assertAlmostEqual(dimension, expected)
        position = added.primitive_poses[0].position
        self.assertEqual([position.x, position.y, position.z], goal)
        arm.check_released_object.assert_any_call(item["id"], goal, event)
        self.assertEqual(arm.check_released_object.call_count, 2)

    def released_scene(self):
        obj = CollisionObject(id="stock_shelf1")
        obj.header.frame_id = "course_map"
        obj.pose.position.x = -3.89
        obj.pose.position.y = 2.3
        obj.pose.position.z = 0.78
        obj.pose.orientation.z = math.sin(math.pi / 4)
        obj.pose.orientation.w = math.cos(math.pi / 4)
        primitive = Pose()
        primitive.position.x = 0.1
        primitive.orientation.w = 1.0
        obj.primitive_poses = [primitive]
        scene = PlanningScene()
        scene.world.collision_objects = [obj]
        arm = Mock()
        arm.io.transform.return_value = kdl.Frame()
        arm.io.call.return_value.scene = scene
        return arm, scene

    def test_release_check_composes_object_pose_and_primitive_pose(self):
        arm, scene = self.released_scene()
        event = Mock()
        DeliveryArm.check_released_object(arm, "stock_shelf1", [-3.89, 2.4, 0.78], event)
        event.assert_called_once_with(
            "RELEASE_SCENE_VERIFIED", object="stock_shelf1", frame="course_map",
            planning_frame="course_map", position=[-3.89, 2.4, 0.78], attached=[])

    def test_release_check_transforms_moveit_base_frame_back_to_map(self):
        arm, scene = self.released_scene()
        obj = scene.world.collision_objects[0]
        obj.header.frame_id = "base_footprint"
        obj.pose.position.x += 2.0
        arm.io.transform.return_value = kdl.Frame(kdl.Vector(-2.0, 0.0, 0.0))
        event = Mock()
        DeliveryArm.check_released_object(arm, "stock_shelf1", [-3.89, 2.4, 0.78], event)
        arm.io.transform.assert_called_once_with("course_map", "base_footprint")
        self.assertEqual(event.call_args.kwargs["planning_frame"], "base_footprint")
        self.assertEqual(event.call_args.kwargs["position"], [-3.89, 2.4, 0.78])

    def test_release_check_rejects_still_attached_object(self):
        arm, scene = self.released_scene()
        attached = AttachedCollisionObject(link_name="gripper_link")
        attached.object.id = "stock_shelf1"
        scene.robot_state.attached_collision_objects = [attached]
        event = Mock()
        with self.assertRaisesRegex(RuntimeError, "规划场景不一致"):
            DeliveryArm.check_released_object(arm, "stock_shelf1", [-3.89, 2.4, 0.78], event)
        event.assert_not_called()

    def test_release_check_rejects_wrong_position_or_reference_frame(self):
        for wrong in ("position", "frame", "duplicate"):
            with self.subTest(wrong=wrong):
                arm, scene = self.released_scene()
                obj = scene.world.collision_objects[0]
                if wrong == "position":
                    obj.pose.position.x += 0.03
                elif wrong == "frame":
                    obj.header.frame_id = ""
                else:
                    scene.world.collision_objects.append(obj)
                event = Mock()
                with self.assertRaises(RuntimeError):
                    DeliveryArm.check_released_object(
                        arm, "stock_shelf1", [-3.89, 2.4, 0.78], event)
                event.assert_not_called()

    def test_release_check_tolerates_asynchronous_millimetre_tf_jitter(self):
        arm, scene = self.released_scene()
        scene.world.collision_objects[0].pose.position.x += 0.003
        event = Mock()
        DeliveryArm.check_released_object(arm, "stock_shelf1", [-3.89, 2.4, 0.78], event)
        self.assertEqual(event.call_args.args[0], "RELEASE_SCENE_VERIFIED")

    def test_scene_keeps_previously_delivered_carton_in_map_after_driving(self):
        arm = Mock()
        arm.released_items = {"stock_shelf1": ([-3.89, 2.4, 0.78], [0.07, 0.07, 0.09])}
        arm.cfg = {"obstacles": []}
        inventory = [{"id": "stock_shelf2", "position": [1.686, -1.866, 0.78]}]
        with patch("delivery.static_boxes", return_value=[]):
            DeliveryArm.sync_scene(arm, inventory)
        boxes = {obj.id: obj for obj in arm.apply.call_args.args[0]}
        self.assertEqual(set(boxes), {"stock_shelf1", "stock_shelf2"})
        old = boxes["stock_shelf1"]
        self.assertEqual(old.header.frame_id, "course_map")
        self.assertEqual(old.pose.orientation.w, 1.0)
        pos = old.primitive_poses[0].position
        self.assertEqual([pos.x, pos.y, pos.z], [-3.89, 2.4, 0.78])


if __name__ == "__main__":
    unittest.main()
