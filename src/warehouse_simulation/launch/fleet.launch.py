"""在同一个 Gazebo 仓库中启动三台 TIAGo 并分配视觉搬运订单."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    simulation = Path(__file__).with_name('_simulation.py')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='打开 Gazebo 窗口'),
        DeclareLaunchArgument('box_seed', default_value='42', description='纸箱摆放的随机种子'),
        DeclareLaunchArgument('robots', default_value='3', choices=['1', '3'],
                              description='一台车依次配送或三台车协同配送'),
        DeclareLaunchArgument('fault_start', default_value='-1',
                              description='派单后第几仿真秒屏蔽 robot2 位姿，负数关闭'),
        DeclareLaunchArgument('fault_duration', default_value='8.0',
                              description='屏蔽位姿的仿真秒数'),
        DeclareLaunchArgument('overhead', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'orders', default_value='shelf1:C,shelf2:A,shelf5:B',
            description='用逗号分隔三个取送任务，每项按 货架:分拣台 填写',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation)),
            launch_arguments={'scenario': 'fleet'}.items(),
        ),
    ])
