"""Lab14: the Lab12 real camera/Nav2 stack plus energy-aware BT and sim battery."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package = FindPackageShare('course_ugv')
    args = [DeclareLaunchArgument('energy_params_file', default_value=PathJoinSubstitution([package, 'config', 'bt_energy.yaml'])),
            DeclareLaunchArgument('artifact_dir', default_value=''),
            DeclareLaunchArgument('bt_python', default_value='/usr/bin/python3'),
            DeclareLaunchArgument('battery_scenario', default_value='low_battery'),
            DeclareLaunchArgument('battery_trigger_distance', default_value='1.0')]
    simtime = ParameterValue(LaunchConfiguration('use_sim_time', default='True'), value_type=bool)
    stack = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([package, 'launch', 'patrol_system.launch.py'])),
        launch_arguments={'start_patrol': 'False', 'autostart': 'False'}.items())
    startup = Node(package='course_ugv', executable='nav2_startup', name='lab14_nav2_startup',
                   output='screen')
    battery = Node(package='course_ugv', executable='sim_battery', name='sim_battery', output='screen',
                   parameters=[{'use_sim_time': simtime,
                                'scenario': LaunchConfiguration('battery_scenario'),
                                'trigger_distance': ParameterValue(LaunchConfiguration('battery_trigger_distance'), value_type=float)}])
    bt = Node(package='course_ugv', executable='bt_energy', name='bt_energy',
              prefix=LaunchConfiguration('bt_python'), output='screen',
              parameters=[LaunchConfiguration('energy_params_file'),
                          {'use_sim_time': simtime, 'artifact_dir': LaunchConfiguration('artifact_dir')}])
    return LaunchDescription([*args, stack, battery, bt, startup])
