"""在信号灯仓库中依次加载两台 TIAGo，然后启动路口控制器."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    simulation = Path(__file__).with_name('_simulation.py')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='打开 Gazebo 窗口'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation)),
            launch_arguments={'scenario': 'crossing'}.items(),
        ),
    ])
