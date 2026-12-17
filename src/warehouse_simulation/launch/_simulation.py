"""单车导航、协同搬运和双车路口演示共用的 Gazebo 启动流程."""

import importlib.util
import math
import os
from pathlib import Path
import socket
from urllib.parse import urlsplit

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# 初始位姿 [x, y, yaw]，单位为米和弧度。仿真与路口控制器共用这些数值。
START_EW = [-2.2, 0.0, 0.0]
START_NS = [0.6, -3.6, math.pi / 2]


def robot_nodes(robot, start):
    """各车使用自己的控制器配置、ROS 命名空间和 TF 话题."""
    from course_warehouse.description import controllers, description

    config = Path(launch_config.log_dir) / f'{robot}_controllers.yaml'
    controllers(robot, config)
    urdf = description(robot, config)
    publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=robot,
        parameters=[{
            'use_sim_time': True,
            'robot_description': ParameterValue(urdf, value_type=str),
        }],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        output='log',
        on_exit=Shutdown(reason=f'{robot} 状态发布器退出'),
    )
    x, y, yaw = start
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name=f'{robot}_spawn',
        arguments=[
            '-entity', robot, '-topic', f'/{robot}/robot_description',
            '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(yaw),
            '-timeout', '150',
        ],
        output='screen',
    )
    activate = Node(
        package='controller_manager',
        executable='spawner',
        name=f'{robot}_controllers',
        arguments=[
            'joint_state_broadcaster', 'mobile_base_controller', 'arm_controller',
            'torso_controller', 'head_controller', 'gripper_controller',
            '-c', f'/{robot}/controller_manager', '--controller-manager-timeout', '150',
            '--activate-as-group',
        ],
        output='screen',
    )
    return publisher, spawn, activate, urdf


def delivery_scene():
    """读取安装目录中的场景生成器."""
    prefix = Path(get_package_prefix('warehouse_simulation'))
    script = prefix / 'lib/warehouse_simulation/delivery_scene.py'
    spec = importlib.util.spec_from_file_location('delivery_scene', script)
    scene = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(scene)
    return scene


def motion_planner(robot, urdf, tf):
    """复用 TIAGo 的运动学、关节限制和 PAL 夹爪控制器配置."""
    from moveit_configs_utils import MoveItConfigsBuilder

    robot_file = Path(launch_config.log_dir) / f'{robot}.urdf'
    robot_file.write_text(urdf)
    config = (
        MoveItConfigsBuilder('tiago')
        .robot_description(file_path=str(robot_file))
        .robot_description_semantic(
            file_path='config/srdf/tiago.srdf.xacro',
            mappings={
                'arm_type': 'tiago-arm', 'end_effector': 'pal-gripper',
                'base_type': 'pmb2', 'ft_sensor': 'schunk-ft',
            },
        )
        .robot_description_kinematics(file_path='config/kinematics_kdl.yaml')
        .trajectory_execution(file_path='config/controllers/controllers_pal-gripper.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs().to_dict()
    )
    config.update(
        robot_description=ParameterValue(urdf, value_type=str),
        use_sim_time=True,
        moveit_controller_manager='moveit_simple_controller_manager/MoveItSimpleControllerManager',
        publish_robot_description_semantic=True,
    )
    config['ompl']['path_tolerance'] = 0.005
    for group in ('arm', 'arm_torso'):
        config['ompl'][group]['longest_valid_segment_fraction'] = 0.001
    for name, limits in config['robot_description_planning']['joint_limits'].items():
        limits.update(has_acceleration_limits=True,
                      max_acceleration=0.3 if name == 'torso_lift_joint' else 1.0)
    # Humble 的 MoveIt 2.5.10 关闭时，控制器库可能早于其 ROS 回调组卸载。
    # 仅在 move_group 进程内保留该库，直至节点及回调组完成析构。
    manager = Path(get_package_prefix('moveit_simple_controller_manager'))
    library = manager / 'lib/libmoveit_simple_controller_manager.so'
    preload = os.pathsep.join(filter(None, [str(library), os.getenv('LD_PRELOAD')]))
    return Node(
        package='moveit_ros_move_group',
        executable='move_group',
        namespace=robot,
        ros_arguments=['--log-level', 'warn'],
        parameters=[config],
        additional_env={'LD_PRELOAD': preload},
        remappings=tf,
        output='log',
        on_exit=Shutdown(reason=f'{robot} MoveIt 规划节点退出'),
    )


def after_success(process, next_process):
    """上一阶段成功退出才执行下一阶段，避免按固定秒数猜测加载时间."""
    def advance(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [Shutdown(reason=f'{event.process_name} 启动失败')]
        return [next_process]

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=advance))


def start(context):
    # 避免另一个 Gazebo 正在运行时把车加入已有世界。
    uri = urlsplit(context.environment.get('GAZEBO_MASTER_URI', 'http://127.0.0.1:11345'))
    address = (uri.hostname or '127.0.0.1', uri.port or 11345)
    try:
        with socket.create_connection(address, timeout=1):
            raise RuntimeError(f'Gazebo 端口 {address[1]} 已占用，请先关闭原仿真。')
    except ConnectionRefusedError:
        pass

    scenario = LaunchConfiguration('scenario').perform(context)
    fleet = scenario == 'fleet'
    vision = scenario == 'vision'
    patrol = scenario == 'patrol'
    delivery = scenario in ('delivery', 'vision', 'fleet')
    starts = {'robot1': START_EW}
    if scenario == 'crossing':
        starts['robot2'] = START_NS
    share = Path(get_package_share_directory('warehouse_simulation'))
    environment = []
    if delivery or patrol:
        scene = delivery_scene()
        world = Path(launch_config.log_dir) / f'{scenario}.world'
        task_params = {'use_sim_time': True}
        # Gazebo 本身也声明 seed，只把 box_seed 用于生成货位。
        if fleet or vision or patrol:
            seed = LaunchConfiguration('box_seed').perform(context)
            task_params['run_dir'] = str(launch_config.log_dir)
        if fleet:
            orders = LaunchConfiguration('orders').perform(context)
            count = int(LaunchConfiguration('robots').perform(context))
            starts = dict(list(scene.ROBOT_STARTS.items())[:count])
            scene.build_fleet_world(
                share, world, orders, seed, robots=starts,
                overhead=LaunchConfiguration('overhead').perform(context) == 'true')
            task_params['orders'] = ParameterValue(orders, value_type=str)
            task_params['robots'] = count
            task_params['fault_start'] = ParameterValue(
                LaunchConfiguration('fault_start'), value_type=float)
            task_params['fault_duration'] = ParameterValue(
                LaunchConfiguration('fault_duration'), value_type=float)
        elif patrol:
            source = LaunchConfiguration('stock_shelf').perform(context)
            scene.build_world(share, world, source, seed=seed,
                              overhead=LaunchConfiguration('overhead').perform(context) == 'true')
            task_params['route'] = ParameterValue(LaunchConfiguration('route'), value_type=str)
            task_params['search'] = ParameterValue(LaunchConfiguration('search'), value_type=bool)
        else:
            source = LaunchConfiguration('source').perform(context)
            scene.build_world(share, world, source, seed=seed if vision else None)
            task_params.update(
                source=ParameterValue(source, value_type=str),
                destination=ParameterValue(LaunchConfiguration('destination'), value_type=str),
                vision=vision,
            )
        plugin_dir = Path(get_package_prefix('warehouse_grasp_sim')) / 'lib'
        environment.append(
            AppendEnvironmentVariable('GAZEBO_PLUGIN_PATH', str(plugin_dir), prepend=True))
    else:
        world = share / 'worlds' / (
            'warehouse_cross.world' if scenario == 'navigation' else 'warehouse_signals.world')
    gazebo = Path(get_package_share_directory('gazebo_ros')) / 'launch' / 'gazebo.launch.py'
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo)),
        launch_arguments={
            'world': str(world),
            'gui': LaunchConfiguration('gui'),
            'server_required': 'true',
            'gui_required': 'true',
        }.items(),
    )
    publishers, stages, workers = [], [], []
    for robot, pose in starts.items():
        state, spawn, activate, urdf = robot_nodes(robot, pose)
        publishers.append(state)
        stages.extend([spawn, activate])
        if scenario == 'crossing':
            continue
        tf = [('/tf', f'/{robot}/tf'), ('/tf_static', f'/{robot}/tf_static')]
        goals = [('/warehouse/goal', '/warehouse/delivery_goal')] if delivery and not fleet else []
        target = 'idle' if delivery or patrol else LaunchConfiguration('target')
        nav_params = {
            'use_sim_time': True,
            'start': [float(value) for value in pose],
            'target': ParameterValue(target, value_type=str),
        }
        if fleet:
            nav_params.update(robot=robot, fleet=True)
        if scenario == 'navigation':
            nav_params['controller'] = ParameterValue(LaunchConfiguration('controller'),
                                                      value_type=str)
        workers.append(Node(
            package='warehouse_simulation',
            executable='navigate.py',
            name=f'{robot}_navigation' if fleet else None,
            parameters=[nav_params],
            remappings=tf + goals,
            additional_env={'PYTHONNOUSERSITE': '1'},
            output='screen',
            on_exit=Shutdown(reason=f'{robot} 导航节点退出'),
        ))
        if delivery:
            workers.append(motion_planner(robot, urdf, tf))
    if scenario == 'crossing':
        workers.append(Node(
            package='warehouse_simulation',
            executable='crossing_controller.py',
            parameters=[{'use_sim_time': True, 'start_ew': START_EW, 'start_ns': START_NS}],
            output='screen',
            on_exit=Shutdown(reason='路口控制器退出'),
        ))
    if delivery or patrol:
        executable = 'patrol.py' if patrol else ('fleet.py' if fleet else 'delivery.py')
        workers.append(Node(
            package='warehouse_simulation',
            executable=executable,
            parameters=[task_params],
            remappings=[] if fleet else tf,
            additional_env={'PYTHONNOUSERSITE': '1'},
            output='screen',
        ))

    # 先逐台生成车辆并激活全部控制器，再拉起导航、规划和任务节点。
    sequence = [after_success(a, b) for a, b in zip(stages, stages[1:] + workers[:1])]
    for before, after in zip(workers, workers[1:]):
        sequence.append(RegisterEventHandler(
            OnProcessStart(target_action=before, on_start=[after])))

    # Humble 的 gazebo_ros 启动脚本会显式传递搜索路径。GPU 激光雷达
    # 初始化时还需要 Classic 11 自带的材质和着色器。
    gazebo_share = Path('/usr/share/gazebo-11')
    pal_share = Path(get_package_share_directory('tiago_description')).parent
    return [
        AppendEnvironmentVariable('GAZEBO_RESOURCE_PATH', str(gazebo_share), prepend=True),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', str(gazebo_share / 'models'), prepend=True),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', str(pal_share), prepend=True),
        *environment,
        simulation,
        *publishers,
        *sequence,
        stages[0],
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=start)])
