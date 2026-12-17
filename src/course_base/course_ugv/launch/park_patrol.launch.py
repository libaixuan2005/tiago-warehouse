"""园区自主巡检无人系统 —— 一键完整 demo。

一条命令拉起「仿真 + Nav2(含SLAM) + 感知(YOLOv8) + 巡逻决策(FSM) + 上报记录 + RViz」，
在 RViz 里用 2D Pose Estimate 定一次初始位姿即可开始自主巡检。

用法：
  # 默认：官方 turtlebot3_world 场景（开箱即跑，推荐先用它验证系统）
  ros2 launch course_ugv park_patrol.launch.py

  # 园区场景（worlds/park_world.sdf，首次使用请按 lab_park_patrol.md 验证）
  ros2 launch course_ugv park_patrol.launch.py world:=park

  # 换更大模型 / 不自动激活 Nav2
  ros2 launch course_ugv park_patrol.launch.py model:=yolov8s.pt autostart:=false

注意：
  · 默认航点对应 park_world 的菱形环线；换成官方世界时请在 config/park_patrol.yaml 里改航点。
  · 无真实 COCO 目标时，可用 tools/fake_detection.py 注入检测，验证「决策→上报」链路。
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('course_ugv')

    world_arg = DeclareLaunchArgument(
        'world', default_value='turtlebot3',
        description='场景：turtlebot3（官方世界，默认）或 park（园区 worlds/park_world.sdf）')
    model_arg = DeclareLaunchArgument(
        'model', default_value='yolov8n.pt',
        description='YOLOv8 权重，如 yolov8n.pt / yolov8s.pt')
    autostart_arg = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='是否自动激活 Nav2 生命周期节点')

    # 场景选择条件（字符串比较，避免引入额外依赖）
    is_park = IfCondition(PythonExpression(["'", LaunchConfiguration('world'), "' == 'park'"]))
    is_official = UnlessCondition(
        PythonExpression(["'", LaunchConfiguration('world'), "' == 'park'"]))

    params_file = PathJoinSubstitution([pkg, 'config', 'park_patrol.yaml'])
    rviz_config = PathJoinSubstitution([pkg, 'rviz', 'sim.rviz'])
    park_world = PathJoinSubstitution([pkg, 'worlds', 'park_world.sdf'])

    # ---------------- 场景 A：官方 turtlebot3_world（开箱即跑）----------------
    sim_official = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare('turtlebot3_gazebo'), '/launch/turtlebot3_world.launch.py']),
        condition=is_official)

    # ---------------- 场景 B：园区 park_world.sdf ----------------
    # 用 gz sim 加载园区 world，再 spawn 一台 TurtleBot3 Waffle Pi。
    # 同时传 gz_args 与 world 两个参数名，以兼容不同版本的 ros_gz_sim
    # （未声明的启动参数会被忽略，不影响执行）。
    # 首次使用请在实验室机器上验证（见 docs/labs/lab_park_patrol.md 第 10 节）。
    sim_park_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare('ros_gz_sim'), '/launch/gz_sim.launch.py']),
        launch_arguments={'gz_args': ['-r -v3 ', park_world],
                          'world': park_world}.items(),
        condition=is_park)

    sim_park_rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare('turtlebot3_gazebo'), '/launch/robot_state_publisher.launch.py']),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=is_park)

    sim_park_spawn = TimerAction(
        period=5.0,
        actions=[Node(
            package='ros_gz_sim', executable='create', name='spawn_turtlebot3',
            arguments=['-name', 'turtlebot3_waffle_pi', '-topic', 'robot_description',
                       '-x', '0.0', '-y', '6.0', '-z', '0.05'],
            output='screen')],
        condition=is_park)

    # ---------------- Nav2（含 SLAM，未知环境直接可用）----------------
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare('nav2_bringup'), '/launch/bringup_launch.py']),
        launch_arguments={
            'use_sim_time': 'true',
            'slam': 'True',
            'autostart': LaunchConfiguration('autostart'),
        }.items())

    # ---------------- 感知 ----------------
    perception = Node(
        package='course_ugv', executable='perception', name='perception',
        parameters=[{'model': LaunchConfiguration('model'),
                     'image_topic': '/camera/image_raw',
                     'conf': 0.5}],
        output='screen')

    # ---------------- 决策（巡逻 + 上报）----------------
    patrol = Node(
        package='course_ugv', executable='park_patrol', name='park_patrol',
        parameters=[params_file], output='screen')

    # ---------------- 上报记录（落 CSV）----------------
    reporter = Node(
        package='course_ugv', executable='park_patrol_report', name='park_patrol_report',
        parameters=[params_file], output='screen')

    # ---------------- 可视化 ----------------
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2',
                arguments=['-d', rviz_config], output='screen')

    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle_pi'),
        world_arg, model_arg, autostart_arg,
        sim_official,
        sim_park_world, sim_park_rsp, sim_park_spawn,
        nav2,
        perception,
        patrol,
        reporter,
        rviz,
    ])
