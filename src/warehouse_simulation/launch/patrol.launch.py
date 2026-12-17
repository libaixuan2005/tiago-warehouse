"""Patrol shelves and report a detected carton before resuming or returning."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    simulation = Path(__file__).with_name("_simulation.py")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("search", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("overhead", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("route", default_value="shelf4,shelf3,shelf1",
                              description="逗号分隔的巡逻货架，最后自动返航"),
        DeclareLaunchArgument("stock_shelf", default_value="shelf3",
                              choices=[f"shelf{i}" for i in range(1, 7)],
                              description="仿真摆放纸箱的货架，巡逻节点只使用相机观察"),
        DeclareLaunchArgument("box_seed", default_value="42",
                              description="整数、random，或用 empty 测试全空货架"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation)),
            launch_arguments={"scenario": "patrol"}.items()),
    ])
