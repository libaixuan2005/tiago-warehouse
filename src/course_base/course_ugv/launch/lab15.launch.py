"""Lab15 controlled evaluations: actual YOLO, delay relay, robust decision BT."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration,PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package=FindPackageShare('course_ugv')
    args=[DeclareLaunchArgument('robust_params_file',default_value=PathJoinSubstitution([package,'config','bt_robust.yaml'])),
          DeclareLaunchArgument('artifact_dir',default_value=''),
          DeclareLaunchArgument('bt_python',default_value='/usr/bin/python3'),
          DeclareLaunchArgument('initial_delay_s',default_value='0.0')]
    simtime=ParameterValue(LaunchConfiguration('use_sim_time',default='True'),value_type=bool)
    stack=IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([package,'launch','patrol_system.launch.py'])),
        launch_arguments={'start_patrol':'False','autostart':'False','publish_metrics':'True',
                          'detection_output':'/detections_raw'}.items())
    startup=Node(package='course_ugv',executable='nav2_startup',name='lab15_nav2_startup',output='screen')
    battery=Node(package='course_ugv',executable='sim_battery',name='sim_battery',
                 parameters=[{'use_sim_time':simtime,'scenario':'nominal'}],output='screen')
    relay=Node(package='course_ugv',executable='detection_relay',name='detection_relay',
               parameters=[{'use_sim_time':simtime,'initial_delay_s':ParameterValue(LaunchConfiguration('initial_delay_s'),value_type=float)}],output='screen')
    bt=Node(package='course_ugv',executable='bt_robust',name='bt_robust',prefix=LaunchConfiguration('bt_python'),
            parameters=[LaunchConfiguration('robust_params_file'),{'use_sim_time':simtime,'artifact_dir':LaunchConfiguration('artifact_dir')}],output='screen')
    return LaunchDescription([*args,stack,startup,battery,relay,bt])
