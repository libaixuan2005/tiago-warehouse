#!/usr/bin/env python3
"""Start Nav2 only after lifecycle services have had time for DDS discovery.

All waits are bounded and use wall time. This avoids racing manager autostart
against newly created service response endpoints on repeated local launches.
"""
import time
import rclpy
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class Nav2Startup(Node):
    def __init__(self):
        super().__init__('lab14_nav2_startup')

    def run(self):
        names = ['map_server', 'amcl', 'controller_server', 'smoother_server',
                 'planner_server', 'behavior_server', 'bt_navigator',
                 'waypoint_follower', 'velocity_smoother']
        clients = [self.create_client(GetState, f'/{name}/get_state') for name in names]
        managers = [self.create_client(ManageLifecycleNodes, f'/lifecycle_manager_{part}/manage_nodes')
                    for part in ['localization', 'navigation']]
        deadline = time.monotonic()+30.
        try:
            for client in [*clients, *managers]:
                while rclpy.ok() and time.monotonic() < deadline:
                    if client.wait_for_service(timeout_sec=.2):
                        break
                    rclpy.spin_once(self, timeout_sec=.02)
                else:
                    if not rclpy.ok():
                        raise ExternalShutdownException()
                    raise RuntimeError('Nav2 lifecycle service discovery timeout')
            # A ready request endpoint need not imply the reverse response
            # endpoint has completed discovery. Allow a short explicit grace.
            end = time.monotonic()+3.
            while rclpy.ok() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=.05)
            for part, client in zip(['localization', 'navigation'], managers):
                self.get_logger().info(f'All services discovered; starting {part}')
                request = ManageLifecycleNodes.Request()
                request.command = ManageLifecycleNodes.Request.STARTUP
                future = client.call_async(request)
                end = time.monotonic()+60.
                while rclpy.ok() and not future.done() and time.monotonic() < end:
                    rclpy.spin_once(self, timeout_sec=.05)
                if not rclpy.ok():
                    raise ExternalShutdownException()
                if not future.done() or future.result() is None or not future.result().success:
                    raise RuntimeError(f'{part} startup failed or timed out')
                self.get_logger().info(f'{part} activated successfully')
        finally:
            for client in [*clients, *managers]:
                self.destroy_client(client)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Nav2Startup()
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
