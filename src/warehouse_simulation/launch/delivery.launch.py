"""启动单台 TIAGo，从指定货架搬运货物到分拣台."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    simulation = Path(__file__).with_name('_simulation.py')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='打开 Gazebo 窗口'),
        DeclareLaunchArgument(
            'source', default_value='shelf3', choices=[f'shelf{i}' for i in range(1, 7)],
            description='取货货架',
        ),
        DeclareLaunchArgument(
            'destination', default_value='B', choices=['A', 'B', 'C'],
            description='送货分拣台',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation)),
            launch_arguments={'scenario': 'delivery'}.items(),
        ),
    ])
