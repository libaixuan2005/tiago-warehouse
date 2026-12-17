"""使用头部相机定位随机摆放的纸箱，然后搬运到分拣台."""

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
        DeclareLaunchArgument(
            'box_seed', default_value='random',
            description='使用 random 随机摆放，整数复现货位，empty 测试空架',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation)),
            launch_arguments={'scenario': 'vision'}.items(),
        ),
    ])
