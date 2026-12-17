"""在十字路口仓库中启动一台 TIAGo 和自主导航节点."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    simulation = Path(__file__).with_name('_simulation.py')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='打开 Gazebo 窗口'),
        DeclareLaunchArgument('controller', default_value='rule', choices=['rule', 'imitation']),
        DeclareLaunchArgument(
            'target', default_value='shelf5',
            description='初始目标 shelf1 至 shelf6、A、B、C、home，或 idle 等待指令',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation)),
            launch_arguments={'scenario': 'navigation'}.items(),
        ),
    ])
