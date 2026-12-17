"""External test fixture. Observe a committed trip and spawn an unannounced crate."""
import json
import math
from pathlib import Path

from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as NavPath
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

SIZE = .54
MODEL = 'wall_roadblock'


def model():
    box = f'<geometry><box><size>{SIZE} {SIZE} .86</size></box></geometry>'
    return f"""<sdf version="1.6"><model name="{MODEL}"><static>true</static>
    <link name="crate"><collision name="body">{box}</collision>
    <visual name="paint">{box}<material><ambient>1 .10 .03 1</ambient>
    <diffuse>1 .10 .03 1</diffuse></material></visual>
    <visual name="band"><geometry><box><size>.55 .55 .12</size></box></geometry>
    <material><ambient>1 .87 .14 1</ambient><diffuse>1 .87 .14 1</diffuse></material>
    </visual></link></model></sdf>"""


class Challenge(Node):
    def __init__(self):
        super().__init__('warehouse_obstacle_test')
        self.stage = self.declare_parameter('stage', 'audit').value
        self.output = Path(self.declare_parameter('output', '').value)
        self.info = dict(stage=self.stage, spawned=False)
        self.write()
        self.poses = {}
        self.client = self.create_client(SpawnEntity, '/spawn_entity')
        if self.stage == 'brief':
            self.delete = self.create_client(DeleteEntity, '/delete_entity')
        self.sent = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for robot in ('robot1', 'robot2', 'robot3'):
            topic = '/warehouse/'+robot
            self.create_subscription(NavPath, topic+'/path',
                                     lambda msg, r=robot: self.route(r, msg), qos)
            self.create_subscription(PoseStamped, topic+'/pose',
                                     lambda msg, r=robot: self.pose(r, msg), 1)

    def write(self):
        self.output.write_text(json.dumps(self.info, indent=2)+'\n')

    def route(self, robot, msg):
        if self.sent or 'robot' in self.info or len(msg.poses) < 3:
            return
        a, b, goal = [msg.poses[i].pose.position for i in (0, 1, -1)]
        if self.stage in ('brief', 'audit') and robot != 'robot1':
            return
        # The carry test blocks the route to packing station B.
        if self.stage == 'carry' and math.hypot(goal.x+7.38, goal.y) > .02:
            return
        length = math.hypot(b.x-a.x, b.y-a.y)
        if length < 3.65:
            return
        fraction = min(.55, 3.9/length)
        self.info.update(robot=robot, start=[a.x, a.y], goal=[goal.x, goal.y],
                         center=[a.x+(b.x-a.x)*fraction, a.y+(b.y-a.y)*fraction],
                         size=SIZE)

    def pose(self, robot, msg):
        p = msg.pose.position
        self.poses[robot] = (p.x, p.y)
        if self.sent or self.info.get('robot') != robot or len(self.poses) != 3:
            return
        pos = self.poses[robot]
        center = self.info['center']
        if math.dist(pos, self.info['start']) < .35 or not self.client.service_is_ready():
            return
        if any(math.dist(p, center) < 1.35 for p in self.poses.values()):
            return
        self.sent = True
        request = SpawnEntity.Request(name=MODEL, xml=model(), reference_frame='world')
        request.initial_pose.position.x, request.initial_pose.position.y = center
        request.initial_pose.position.z = .43
        request.initial_pose.orientation.w = 1.
        self.info.update(request_s=self.get_clock().now().nanoseconds*1e-9, pose=pos)
        self.client.call_async(request).add_done_callback(self.spawned)

    def spawned(self, future):
        response = future.result()
        self.info.update(spawned=response.success, response=response.status_message,
                         confirmed_s=self.get_clock().now().nanoseconds*1e-9)
        self.write()
        self.get_logger().info(json.dumps(self.info))
        if self.stage == 'brief' and response.success:
            self.timer = self.create_timer(.4, self.remove)

    def remove(self):
        self.timer.cancel()
        self.delete.call_async(DeleteEntity.Request(name=MODEL)).add_done_callback(self.removed)

    def removed(self, future):
        self.info.update(removed=future.result().success,
                         removed_s=self.get_clock().now().nanoseconds*1e-9)
        self.write()
        self.get_logger().info(json.dumps(self.info))


def main():
    rclpy.init()
    node = Challenge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
