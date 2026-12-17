from unittest.mock import Mock, patch

import PyKDL as kdl
import pytest
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
from moveit_msgs.srv import GetPlanningScene

from warehouse_simulation_v2.fulfillment import DeliveryArm, ShipmentArm, box


def test_release_skips_only_known_absent_attachments():
    arm = object.__new__(ShipmentArm)
    arm.io = Mock()
    response = GetPlanningScene.Response()
    arm.io.call.return_value = response
    carton = AttachedCollisionObject()
    carton.object.id = 'stock_shelf8'
    remove = AttachedCollisionObject()
    remove.object.id = carton.object.id
    remove.object.operation = CollisionObject.REMOVE
    with patch.object(DeliveryArm, 'apply') as apply:
        arm.apply(attached=[carton])
        arm.io.call.assert_not_called()
        apply.assert_called_once_with((), [carton], None)
        apply.reset_mock()
        response.scene.robot_state.attached_collision_objects = [carton]
        arm.apply(attached=[remove])
        apply.assert_called_once_with((), [remove], None)
        response.scene.robot_state.attached_collision_objects = []
        arm.apply(attached=[remove])
        assert apply.call_count == 1
        # Idempotent removal must not suppress unrelated world updates.
        arm.apply(objects=[carton.object], attached=[remove])
        apply.assert_called_with([carton.object], [], None)


def released_scene():
    arm = object.__new__(ShipmentArm)
    arm.io = Mock()
    response = GetPlanningScene.Response()
    arm.io.call.return_value = response
    goal = [.7, 0., .78]
    world = response.scene.world
    world.collision_objects = [box('cargo', goal, [.1]*3, 'base_footprint')]
    arm.io.transform.return_value = kdl.Frame()
    arm.apply = Mock(side_effect=lambda objects: setattr(world, 'collision_objects', objects))
    arm.check_released_object('cargo', goal, Mock())
    return arm, world, goal


def test_only_verified_stationary_carton_reprojects_after_base_drifts():
    arm, world, goal = released_scene()
    event = Mock()
    arm.io.transform.side_effect = lambda _, ref: (
        kdl.Frame(kdl.Vector(0., .025, 0.)) if ref == 'base_footprint' else kdl.Frame())
    arm.check_released_object('cargo', goal, event)
    assert [c.args[0] for c in event.call_args_list] == [
        'RELEASE_REPROJECTED', 'RELEASE_SCENE_VERIFIED']
    assert world.collision_objects[0].header.frame_id == 'course_map'
    assert event.call_args.kwargs['position'] == goal


@pytest.mark.parametrize('fault', ['missing', 'attached', 'duplicate', 'moved', 'large_drift'])
def test_reprojection_cannot_hide_an_inconsistent_scene(fault):
    arm, world, goal = released_scene()
    if fault == 'missing':
        world.collision_objects = []
    elif fault == 'attached':
        a = AttachedCollisionObject()
        a.object.id = 'cargo'
        arm.io.call.return_value.scene.robot_state.attached_collision_objects = [a]
    elif fault == 'duplicate':
        world.collision_objects.append(world.collision_objects[0])
    elif fault == 'moved':
        world.collision_objects = [box('cargo', [.7, .025, .78], [.1]*3, 'base_footprint')]
    else:
        arm.io.transform.return_value = kdl.Frame(kdl.Vector(0., .08, 0.))
    with pytest.raises(RuntimeError):
        arm.check_released_object('cargo', goal, Mock())
    arm.apply.assert_not_called()
