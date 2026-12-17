"""Lab 3：仿真 + SLAM Toolbox 在线建图 + RViz。
键盘遥控机器人走一圈即可生成地图（lab03 步骤）。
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
                [FindPackageShare('slam_toolbox'),
                 '/launch/online_async_launch.py']),
            launch_arguments={'use_sim_time': 'True'}.items()),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', rviz], output='screen'),
    ])
