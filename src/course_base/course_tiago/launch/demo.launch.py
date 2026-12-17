"""TIAGo simulator + tuned MoveIt + modular course nodes."""
import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def start(context):
    from course_tiago.world import generate
    share=Path(get_package_share_directory('course_tiago'))
    world=Path(tempfile.gettempdir())/f'course_tiago_{os.getuid()}_{os.environ.get("ROS_DOMAIN_ID","76")}.world'
    generate(share/'config/scene.yaml',world,
             missing_color='red' if LaunchConfiguration('fault').perform(context)=='missing_target' else None)
    tiago=get_package_share_directory('tiago_gazebo')
    simulation=IncludeLaunchDescription(PythonLaunchDescriptionSource(tiago+'/launch/tiago_gazebo.launch.py'),
        launch_arguments={'is_public_sim':'True','gazebo_version':'classic','arm_type':'tiago-arm',
            'end_effector':'pal-gripper','world_name':str(world),'moveit':'False',
            'gzclient':LaunchConfiguration('gui').perform(context)}.items())
    config=(MoveItConfigsBuilder('tiago')
        .robot_description_semantic(file_path='config/srdf/tiago.srdf.xacro',mappings={
            'arm_type':'tiago-arm','end_effector':'pal-gripper','base_type':'pmb2','ft_sensor':'schunk-ft'})
        .robot_description_kinematics(file_path='config/kinematics_kdl.yaml')
        .trajectory_execution(file_path='config/controllers/controllers_pal-gripper.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .planning_pipelines(pipelines=['ompl'],default_planning_pipeline='ompl')
        .to_moveit_configs().to_dict())
    config['ompl']['path_tolerance']=.005
    config['ompl']['arm_torso']['longest_valid_segment_fraction']=.001
    config['ompl']['arm']['longest_valid_segment_fraction']=.001
    for name,limits in config.get('robot_description_planning',{}).get('joint_limits',{}).items():
        limits['has_acceleration_limits']=True
        limits['max_acceleration']=.3 if name=='torso_lift_joint' else 1.
    move_group=Node(package='moveit_ros_move_group',executable='move_group',output='log',
        parameters=[config,{'use_sim_time':True,'publish_robot_description_semantic':True,
                            'robot_description_timeout':60.}])
    perception=Node(package='course_tiago',executable='perception',output='screen')
    localization=Node(package='course_tiago',executable='localization',output='screen')
    mission=Node(package='course_tiago',executable='mission',output='screen',
        arguments=['--instruction',LaunchConfiguration('instruction').perform(context),
            '--backend',LaunchConfiguration('backend').perform(context),
            '--output',LaunchConfiguration('output').perform(context)],
        condition=IfCondition(LaunchConfiguration('run')))
    logger=Node(package='course_tiago',executable='course_report_logger',output='log',
        parameters=[{'use_sim_time':True,'csv_path':os.path.expanduser(
            LaunchConfiguration('output').perform(context))+'/course_reports.csv'}])
    return [simulation,move_group,TimerAction(period=25.,actions=[localization,perception,logger,mission])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='True'),
        DeclareLaunchArgument('run',default_value='False'),
        DeclareLaunchArgument('fault',default_value='none',choices=['none','missing_target']),
        DeclareLaunchArgument('instruction',default_value='把红色方块送到A区'),
        DeclareLaunchArgument('backend',default_value='rules'),
        DeclareLaunchArgument('output',default_value=os.path.expanduser('~/tiago_course_ws/results/demo')),
        OpaqueFunction(function=start),
    ])
