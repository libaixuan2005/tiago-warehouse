"""One Gazebo world, three isolated TIAGo control/TF/MoveIt stacks."""
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,IncludeLaunchDescription,TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share
from moveit_configs_utils import MoveItConfigsBuilder


def start(context):
    from course_warehouse.world import generate
    from course_warehouse.description import controllers,description
    count=int(LaunchConfiguration('robots').perform(context))
    run=Path(LaunchConfiguration('output').perform(context));run.mkdir(parents=True,exist_ok=True)
    cfg=generate(Path(share('course_warehouse'))/'config/warehouse.yaml',run/'warehouse.world',
      int(LaunchConfiguration('seed').perform(context)),count,
      missing=LaunchConfiguration('missing').perform(context))
    # PAL mesh paths resolve from package:// through the installed package prefix.
    os.environ['GAZEBO_MODEL_PATH']=os.pathsep.join(['/opt/ros/humble/share',os.environ.get('GAZEBO_MODEL_PATH','')])
    sim=IncludeLaunchDescription(PythonLaunchDescriptionSource(share('gazebo_ros')+'/launch/gazebo.launch.py'),
      launch_arguments={'world':str(run/'warehouse.world'),'gui':LaunchConfiguration('gui').perform(context)}.items())
    actions=[sim]
    actions.append(Node(package='course_tiago',executable='course_report_logger',name='warehouse_course_report',
      parameters=[{'use_sim_time':True,'csv_path':str(run/'course_reports.csv')}],output='log'))
    for index,(robot,pose) in enumerate(list(cfg['robots'].items())[:count]):
        control=run/(robot+'_controllers.yaml');controllers(robot,control)
        urdf=description(robot,control);(run/(robot+'.urdf')).write_text(urdf)
        tf=[('/tf','/'+robot+'/tf'),('/tf_static','/'+robot+'/tf_static')]
        actions.append(Node(package='robot_state_publisher',executable='robot_state_publisher',namespace=robot,
          parameters=[{'use_sim_time':True,'robot_description':urdf}],remappings=tf,output='log'))
        spawn=Node(package='gazebo_ros',executable='spawn_entity.py',name=robot+'_spawn',
          arguments=['-entity',robot,'-topic','/'+robot+'/robot_description',
            '-x',str(pose[0]),'-y',str(pose[1]),'-z','.01','-Y',str(pose[2]),'-timeout','150'],output='log')
        actions.append(TimerAction(period=3.+index*14,actions=[spawn]))
        spawners=[]
        for name in ['joint_state_broadcaster','mobile_base_controller','arm_controller','torso_controller','head_controller','gripper_controller']:
            spawners.append(Node(package='controller_manager',executable='spawner',name=robot+'_'+name+'_spawner',
              arguments=[name,'-c','/'+robot+'/controller_manager','--controller-manager-timeout','150'],output='log'))
        actions.append(TimerAction(period=7.+index*14,actions=spawners))
        config=(MoveItConfigsBuilder('tiago')
          .robot_description_semantic(file_path='config/srdf/tiago.srdf.xacro',mappings={
            'arm_type':'tiago-arm','end_effector':'pal-gripper','base_type':'pmb2','ft_sensor':'schunk-ft'})
          .robot_description_kinematics(file_path='config/kinematics_kdl.yaml')
          .trajectory_execution(file_path='config/controllers/controllers_pal-gripper.yaml')
          .joint_limits(file_path='config/joint_limits.yaml')
          .planning_pipelines(pipelines=['ompl'],default_planning_pipeline='ompl').to_moveit_configs().to_dict())
        config.update(robot_description=urdf,use_sim_time=True,
          moveit_controller_manager='moveit_simple_controller_manager/MoveItSimpleControllerManager',
          publish_robot_description_semantic=True)
        config['ompl']['path_tolerance']=.005
        for group in ['arm','arm_torso']:config['ompl'][group]['longest_valid_segment_fraction']=.001
        for name,limits in config.get('robot_description_planning',{}).get('joint_limits',{}).items():
            limits.update(has_acceleration_limits=True,max_acceleration=.3 if name=='torso_lift_joint' else 1.)
        actions.append(TimerAction(period=13.+index*14,actions=[
          Node(package='moveit_ros_move_group',executable='move_group',namespace=robot,parameters=[config],remappings=tf,output='log'),
          Node(package='course_warehouse',executable='robot_ready',name=robot+'_ready',arguments=['--robot',robot],output='screen'),
          Node(package='course_warehouse',executable='localization',name=robot+'_localization',arguments=['--robot',robot],output='screen')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
      DeclareLaunchArgument('robots',default_value='3',choices=['1','2','3']),
      DeclareLaunchArgument('seed',default_value='42'),DeclareLaunchArgument('gui',default_value='True'),
      DeclareLaunchArgument('missing',default_value='none',choices=['none','bottle','can','box']),
      DeclareLaunchArgument('output',default_value=os.path.expanduser('~/tiago_course_ws/warehouse/run')),
      OpaqueFunction(function=start)])
