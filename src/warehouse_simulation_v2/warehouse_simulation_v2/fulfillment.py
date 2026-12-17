"""Deliver only from observed shelves. Re-localize each box just before grasping."""
from concurrent.futures import ThreadPoolExecutor
import math

from course_warehouse.io import FleetIO
from moveit_msgs.msg import CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from std_msgs.msg import String
from warehouse_scheduler.assignment import dispatch
from . import legacy  # noqa: F401
from delivery import DeliveryArm, box
from delivery_scene import HEIGHT, SIZE
from fleet import FleetDelivery


class ShipmentArm(DeliveryArm):
    def released_geometry(self, object_id):
        request = GetPlanningScene.Request()
        request.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                         PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        scene = self.io.call(GetPlanningScene, '/get_planning_scene', request).scene
        objects = [o for o in scene.world.collision_objects if o.id == object_id]
        if (len(objects) != 1 or any(a.object.id == object_id
                                     for a in scene.robot_state.attached_collision_objects)):
            raise RuntimeError('释放后的规划场景不一致 '+object_id)
        return objects[0]

    def check_released_object(self, object_id, goal, event):
        # MoveIt stores a world object in base_footprint. Stowing the arm can
        # shift the base estimate while the carton is stationary on the dock.
        obj = self.released_geometry(object_id)
        previous = getattr(self, '_verified_release', None)
        if previous and previous[0].id == object_id:
            old, position = previous
            self._verified_release = None
            if (obj.header.frame_id == old.header.frame_id == 'base_footprint'
                    and obj.pose == old.pose and obj.primitive_poses == old.primitive_poses
                    and obj.primitives == old.primitives and len(obj.primitives) == 1
                    and len(obj.primitive_poses) == 1):
                from course_tiago.ros_io import frame
                root = self.io.transform('course_map', obj.header.frame_id)
                base = root * frame(obj.pose.position, obj.pose.orientation)
                p = obj.primitive_poses[0]
                current = list((base * frame(p.position, p.orientation)).p)
                drift = math.dist(current, position)
                if .005 < drift <= .05:
                    # Reproject only the previously verified, unchanged box.
                    # The original 1 cm check and physical Gazebo check still run.
                    refreshed = box(object_id, position, obj.primitives[0].dimensions)
                    refreshed.pose.orientation.w = 1.
                    self.apply([refreshed])
                    event('RELEASE_REPROJECTED', object=object_id, drift_m=drift)
            return super().check_released_object(object_id, goal, event)

        def remember(phase, **data):
            if phase == 'RELEASE_SCENE_VERIFIED':
                self._verified_release = obj, list(data['position'])
            event(phase, **data)

        return super().check_released_object(object_id, goal, remember)

    def apply(self, objects=(), attached=(), allowed=None):
        # Both place() and the V1 retreat hook ask MoveIt to detach the carton.
        # Suppress redundant REMOVE requests only after checking the actual scene.
        if any(a.object.operation == CollisionObject.REMOVE for a in attached):
            request = GetPlanningScene.Request()
            request.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
            scene = self.io.call(GetPlanningScene, '/get_planning_scene', request).scene
            present = {a.object.id for a in scene.robot_state.attached_collision_objects}
            attached = [a for a in attached if a.object.operation != CollisionObject.REMOVE
                        or not a.object.id or a.object.id in present]
            if not attached and not objects and allowed is None:
                return
        return super().apply(objects, attached, allowed)


class Shipment(FleetDelivery):
    def __init__(self, io, order, fleet):
        # V1's constructor always loads the original six-shelf map.
        self.fleet, self.io = fleet, io
        self.source, self.destination = order
        self.run_dir = fleet.folder / 'deliveries' / io.robot
        if getattr(fleet, 'series', False):
            self.run_dir /= self.source
        self.run_dir.mkdir(parents=True)
        self.vision = True
        self.model = 'stock_' + self.source
        self.cfg = dict(fleet.world.cfg, table_height=HEIGHT, item_dimensions={'box': SIZE})
        self.arm = ShipmentArm(io, self.cfg, {})
        self.arm.released_items = fleet.released_items
        topics = '/warehouse/' + io.robot
        self.nav_topic = topics + '/navigation'
        self.goal = io.create_publisher(String, topics + '/goal', 1)
        self.status = io.create_publisher(String, topics + '/delivery', 10)
        self.navigation = ''
        self.phase = 'INITIALIZING'
        self.contacts = None
        self.receipt = {}
        io.create_subscription(String, '/warehouse_sim/contact_metrics', self.on_contacts, 10)
        io.create_subscription(String, self.nav_topic, self.on_status, 10)

    def event(self, phase, **fields):
        super().event(phase, **fields)
        if phase == 'CARRY':
            self.fleet.update_stock(self.source, state='in_transit', position=None)
        elif phase == 'DELIVERED':
            self.receipt = fields
            self.fleet.update_stock(self.source, state='empty', position=None)


def execute(fleet, robot, order):
    io = FleetIO(robot, 'delivery')
    job = None
    try:
        job = Shipment(io, order, fleet)
        job.run()
        if job.phase != 'DELIVERED':
            fleet.update_stock(order[0], state='uncertain')
        return dict(order=order, phase=job.phase, receipt=job.receipt)
    except Exception as exc:
        if job:
            job.goal.publish(String(data='stop'))
        io.stop()
        fleet.update_stock(order[0], state='uncertain')
        fleet.record('SHIPMENT_FAILED', robot=robot, order=order, reason=str(exc))
        return dict(order=order, phase='FAILED', reason=str(exc))
    finally:
        io.close()


def deliver(fleet, results):
    available = [s for s, row in fleet.inventory.items() if row['state'] == 'available']
    orders, seconds = dispatch(fleet.robots, available, fleet.zones, fleet.costs())
    inbox = getattr(fleet, 'inbox', None)
    with ThreadPoolExecutor(max_workers=len(fleet.robots)) as pool:
        jobs = {}

        def launch(batch, estimate, ids):
            fleet.record('ASSIGNED', orders=batch, travel_estimate_sim_s=estimate, order_ids=ids)
            for robot, (shelf, zone) in batch.items():
                fleet.update_stock(shelf, state='reserved', carrier=robot, destination=zone)
            for robot, order in batch.items():
                jobs[robot] = pool.submit(execute, fleet, robot, order)

        if inbox is not None:
            with inbox.lock:
                inbox.open = True
        launch(orders, seconds, {z: 'initial-'+z for z in fleet.zones})
        try:
            if inbox is not None:
                from .online import process_orders
                process_orders(fleet, jobs, orders, launch)
        finally:
            for robot, future in jobs.items():
                results[robot] = future.result()
    if any(row['phase'] != 'DELIVERED' for row in results.values()):
        raise RuntimeError('有订单未通过搬运验收')
