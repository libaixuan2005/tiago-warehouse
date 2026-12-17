"""Lab 4：仿真 + Nav2 自主导航（同时开 SLAM，无需预建地图）。
RViz 中先用 2D Pose Estimate 定初始位姿，再用 Navigation2 Goal 选目标。
params_file 不覆盖 -> 使用 nav2_bringup 自带默认参数，保证开箱即跑。
想用自调参数见 config/nav2_tuning.yaml 与 lab04 说明。
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    rviz = PathJoinSubstitution(
        [FindPackageShare('course_ugv'), 'rviz', 'sim.rviz'])
    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle_pi'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [FindPackageShare('turtlebot3_gazebo'),
                 '/launch/turtlebot3_world.launch.py'])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [FindPackageShare('nav2_bringup'),
                 '/launch/bringup_launch.py']),
            launch_arguments={
                'use_sim_time': 'True',
                'slam': 'True',
                'autostart': 'True',
            }.items()),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', rviz], output='screen'),
    ])
