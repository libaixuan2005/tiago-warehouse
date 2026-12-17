"""Lab12: saved-map Nav2, real YOLO detections, configurable patrol and reports."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package = FindPackageShare('course_ugv')
    turtlebot = FindPackageShare('turtlebot3_gazebo')
    nav2 = FindPackageShare('nav2_bringup')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    def include(package_name, file_name, arguments=None, condition=None):
        options = {'launch_arguments': (arguments or {}).items()}
        if condition is not None:
            options['condition'] = condition
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package_name), 'launch', file_name])), **options)

    declarations = [
        DeclareLaunchArgument('map', default_value=os.path.expanduser('~/ai-unmanned-systems-course/maps/lab05_map.yaml')),
        DeclareLaunchArgument('patrol_params_file', default_value=PathJoinSubstitution([package, 'config', 'patrol_system.yaml'])),
        DeclareLaunchArgument('nav2_params_file', default_value=PathJoinSubstitution([nav2, 'params', 'nav2_params.yaml'])),
        DeclareLaunchArgument('model', default_value='yolov8n.pt'),
        DeclareLaunchArgument('perception_python', default_value='/usr/bin/python3'),
        DeclareLaunchArgument('use_sim_time', default_value='True'),
        DeclareLaunchArgument('sim', default_value='True'),
        DeclareLaunchArgument('gui', default_value='True'),
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument('image_view', default_value='True'),
        DeclareLaunchArgument('start_patrol', default_value='True'),
        DeclareLaunchArgument('autostart', default_value='True'),
        DeclareLaunchArgument('gazebo_seed', default_value=''),
        DeclareLaunchArgument('frame_stride', default_value='1'),
        DeclareLaunchArgument('publish_metrics', default_value='False'),
        DeclareLaunchArgument('detection_output', default_value='/detections'),
        DeclareLaunchArgument('demo_target', default_value='True'),
        DeclareLaunchArgument('report_csv', default_value=os.path.expanduser('~/lab12_reports.csv')),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
    ]
    server = include('gazebo_ros', 'gzserver.launch.py', {
        'world': PathJoinSubstitution([turtlebot, 'worlds', 'turtlebot3_world.world']),
        'seed': LaunchConfiguration('gazebo_seed')},
        condition=IfCondition(LaunchConfiguration('sim')))
    client = include('gazebo_ros', 'gzclient.launch.py', condition=IfCondition(LaunchConfiguration('gui')))
    rsp = include('turtlebot3_gazebo', 'robot_state_publisher.launch.py',
                  {'use_sim_time': LaunchConfiguration('use_sim_time')},
                  condition=IfCondition(LaunchConfiguration('sim')))
    spawn = include('turtlebot3_gazebo', 'spawn_turtlebot3.launch.py', {
        'x_pose': LaunchConfiguration('x_pose'), 'y_pose': LaunchConfiguration('y_pose')},
        condition=IfCondition(LaunchConfiguration('sim')))
    navigation = include('nav2_bringup', 'bringup_launch.py', {
        'params_file': LaunchConfiguration('nav2_params_file'),
        'map': LaunchConfiguration('map'), 'slam': 'False', 'autostart': LaunchConfiguration('autostart'),
        'use_sim_time': LaunchConfiguration('use_sim_time'), 'use_composition': 'False'})
    perception = Node(package='course_ugv', executable='perception', name='perception',
                      prefix=LaunchConfiguration('perception_python'),
                      parameters=[{'model': LaunchConfiguration('model'), 'image_topic': '/camera/image_raw',
                                   'conf': .5, 'device': 'cpu', 'threads': 4, 'use_sim_time': use_sim_time,
                                   'frame_stride': ParameterValue(LaunchConfiguration('frame_stride'), value_type=int),
                                   'publish_metrics': ParameterValue(LaunchConfiguration('publish_metrics'), value_type=bool)}],
                      remappings=[('/detections', LaunchConfiguration('detection_output'))],
                      output='screen')
    patrol = Node(package='course_ugv', executable='patrol_system', name='patrol_system',
                  parameters=[LaunchConfiguration('patrol_params_file'), {'use_sim_time': use_sim_time}],
                  condition=IfCondition(LaunchConfiguration('start_patrol')), output='screen')
    logger = Node(package='course_ugv', executable='park_patrol_report', name='lab12_report_logger',
                  parameters=[{'report_topic': '/report', 'csv_path': LaunchConfiguration('report_csv'),
                               'use_sim_time': use_sim_time}], output='screen')
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2',
                arguments=['-d', PathJoinSubstitution([nav2, 'rviz', 'nav2_default_view.rviz'])],
                parameters=[{'use_sim_time': use_sim_time}],
                condition=IfCondition(LaunchConfiguration('rviz')), output='screen')
    target = Node(package='gazebo_ros', executable='spawn_entity.py', name='spawn_lab12_target',
                  arguments=['-entity', 'lab12_stop_sign', '-file',
                             PathJoinSubstitution([package, 'worlds', 'lab12_stop_sign.sdf']),
                             '-x', '-0.5', '-y', '-1.15', '-z', '0.0'],
                  condition=IfCondition(LaunchConfiguration('demo_target')), output='screen')
    image_view = Node(package='rqt_image_view', executable='rqt_image_view', name='lab12_camera_view',
                      arguments=['/detections_image'],
                      condition=IfCondition(LaunchConfiguration('image_view')), output='screen')
    return LaunchDescription([SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle_pi'),
                              *declarations, server, client, rsp, spawn, navigation,
                              target, logger, perception, patrol, rviz, image_view])
