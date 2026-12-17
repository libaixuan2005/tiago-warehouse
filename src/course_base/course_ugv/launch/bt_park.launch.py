"""Lab13 BT decision on the tested Lab12 simulator/perception/Nav2 stack."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package = FindPackageShare('course_ugv')
    args = [DeclareLaunchArgument('bt_params_file', default_value=PathJoinSubstitution([package, 'config', 'bt_park.yaml'])),
            DeclareLaunchArgument('artifact_dir', default_value=''),
            DeclareLaunchArgument('bt_python', default_value='/usr/bin/python3')]
    stack = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([package, 'launch', 'patrol_system.launch.py'])),
        launch_arguments={'start_patrol': 'False'}.items())
    bt = Node(package='course_ugv', executable='bt_park', name='bt_park',
              prefix=LaunchConfiguration('bt_python'), output='screen',
              parameters=[LaunchConfiguration('bt_params_file'),
                          {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time', default='True'), value_type=bool),
                           'artifact_dir': LaunchConfiguration('artifact_dir')}])
    return LaunchDescription([*args, stack, bt])
