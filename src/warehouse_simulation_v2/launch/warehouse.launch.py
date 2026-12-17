"""TIAGo fleet on an independently stocked warehouse floor."""
import socket
import json
import os
import subprocess
import sys
from pathlib import Path
from urllib.parse import urlsplit

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from warehouse_simulation_v2.legacy import SHARE, launch_helpers
from warehouse_simulation_v2.scene import CROSS_STARTS, STARTS, build


def start(context):
    settings = {}
    def arg(key):
        return settings[key] if key in settings else LaunchConfiguration(key).perform(context)

    if arg('instruction'):
        if arg('sources') or arg('mission') in ('scene','crossing'):
            raise ValueError('中文指令入口按盘点库存派单，不指定取货架')
        env = os.environ.copy()
        env.pop('PYTHONNOUSERSITE',None)
        env['PYTHONPATH'] = str(Path.home()/'tiago_course_ws/python')+os.pathsep+env.get('PYTHONPATH','')
        proc = subprocess.run([sys.executable,'-B','-m','warehouse_simulation_v2.language',
                               arg('model'),arg('instruction')],env=env,text=True,
                              capture_output=True,timeout=90)
        if proc.returncode:
            raise RuntimeError('中文任务未执行 '+proc.stderr[-500:])
        receipt = json.loads(proc.stdout)
        (Path(launch_config.log_dir)/'semantic.json').write_text(
            json.dumps(receipt,ensure_ascii=False,indent=2))
        settings['mission'] = receipt['action']
        if receipt['action']=='find':
            settings.update(mission='patrol',patrol_action='return')
        if receipt['zones']:
            settings['zones'] = ','.join(receipt['zones'])

    offer_seconds = float(arg('offer_seconds'))
    if not 0 <= offer_seconds <= 90:
        raise ValueError('派单响应时间为 0 至 90 秒')
    if float(arg('fault_start'))>=0 and not 2 <= float(arg('fault_duration')) <= 45:
        raise ValueError('中断测试时长范围 2 至 45 秒')
    count, width = int(arg('robots')), int(arg('width'))
    if not 1 <= count <= 3 or not 0 <= width <= count:
        raise ValueError('robots 限 1 至 3，width 不能超过车数')
    if count != 3 and (arg('mission') == 'crossing' or arg('online') == 'true'
                       or float(arg('fault_start')) >= 0):
        raise ValueError('路口、在线插单及位姿中断实验需三车')
    uri = urlsplit(context.environment.get('GAZEBO_MASTER_URI', 'http://127.0.0.1:11345'))
    port = uri.port or 11345
    try:
        with socket.create_connection((uri.hostname or '127.0.0.1', port), timeout=1):
            raise RuntimeError(f'Gazebo 端口 {port} 被占用，请先关闭旧场景')
    except ConnectionRefusedError:
        pass
    base = launch_helpers()
    folder = Path(launch_config.log_dir)
    world, seed = build(folder, arg('box_seed'), arg('box_count'), arg('overhead') == 'true',
                        outfeed=arg('mission')=='deliver' and (width>0 or len(set(arg('zones').split(',')))<len(arg('zones').split(',')) or arg('online')=='true'))
    gazebo = Path(get_package_share_directory('gazebo_ros')) / 'launch/gazebo.launch.py'
    gazebo_share = Path('/usr/share/gazebo-11')
    env = [('GAZEBO_RESOURCE_PATH', gazebo_share), ('GAZEBO_MODEL_PATH', gazebo_share/'models'),
           ('GAZEBO_MODEL_PATH', SHARE/'models'),
           ('GAZEBO_MODEL_PATH', Path(get_package_share_directory('tiago_description')).parent),
           ('GAZEBO_PLUGIN_PATH', Path(get_package_prefix('warehouse_simulation_v2'))/'lib'),
           ('GAZEBO_PLUGIN_PATH', Path(get_package_prefix('warehouse_grasp_sim'))/'lib')]
    actions = [AppendEnvironmentVariable(key, str(value), prepend=True) for key, value in env]
    actions.append(LogInfo(msg=f'V2 仓库 | 本轮种子 {seed} | 日志 {folder}'))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo)), launch_arguments={
            'world': str(world), 'gui': arg('gui'), 'server_required': 'true',
            'gui_required': 'true'}.items()))
    stage = arg('roadblock')
    crossing = arg('mission') == 'crossing'
    online = arg('online') == 'true'
    if online and (arg('mission') != 'deliver' or arg('sources') or (not width and len(arg('zones').split(',')) >= 3)):
        raise ValueError('在线插单请使用 mission:=deliver 并预留至少一个分拣台，例如 zones:=B')
    delay = float(arg('leader_delay'))
    if not 0 <= delay <= 60 or (delay and (not crossing or arg('traffic') != 'timed')):
        raise ValueError('延误测试限 timed 路口实验，范围 0 至 60 秒')
    if crossing and stage != 'off':
        raise ValueError('通行对照实验使用相同的无路障地图')
    if crossing:
        actions.append(Node(package='warehouse_simulation_v2', executable='v2_observer',
                            parameters=[dict(use_sim_time=True,
                                             output=str(folder/'evaluation/positions.jsonl'))],
                            additional_env={'PYTHONNOUSERSITE': '1'}, output='screen'))
    if stage == 'carry' and (arg('mission') != 'deliver' or 'B' not in
                             [s.strip().upper() for s in arg('zones').split(',')]):
        raise ValueError('带货封路实验需要向 B 台配送')
    if stage != 'off':
        if arg('mission') == 'scene':
            raise ValueError('封路实验需要车辆')
        output = folder/'evaluation/roadblock.json'
        output.write_text('{"spawned":false}')
        actions.append(Node(package='warehouse_simulation_v2', executable='v2_challenge',
                            parameters=[dict(stage=stage, output=str(output), use_sim_time=True)],
                            additional_env={'PYTHONNOUSERSITE': '1'}, output='screen'))
    if arg('mission') == 'scene':
        return actions
    stages, workers = [], []
    common = {'use_sim_time': True, 'layout': str(folder/'layout'), 'traffic': arg('traffic'),
              'tracking': arg('tracking')}
    starts = CROSS_STARTS if crossing else STARTS
    for robot, pose in list(starts.items())[:count]:
        state, spawn, activate, urdf = base.robot_nodes(robot, pose)
        actions.append(state)
        stages.extend([spawn, activate])
        tf = [('/tf', f'/{robot}/tf'), ('/tf_static', f'/{robot}/tf_static')]
        workers.append(Node(
            package='warehouse_simulation_v2', executable='v2_navigate', name=robot+'_nav_v2',
            parameters=[dict(common, robot=robot, start=pose)], remappings=tf, output='screen',
            additional_env={'PYTHONNOUSERSITE': '1'},
            on_exit=Shutdown(reason=robot+' 导航节点退出')))
        if arg('mission') == 'deliver':
            workers.append(base.motion_planner(robot, urdf, tf))
    workers.append(Node(
        package='warehouse_simulation_v2', executable='v2_mission', output='screen',
        additional_env={'PYTHONNOUSERSITE': '1'},
        parameters=[dict(common, run_dir=str(folder/'mission'), leader_delay=delay, online=online,
                         robots=count, width=width, offer_seconds=offer_seconds, sources=ParameterValue(arg('sources'), value_type=str),
                         withdraw=ParameterValue(arg('withdraw'), value_type=str),
                         fault_start=float(arg('fault_start')), fault_duration=float(arg('fault_duration')),
                         return_home=arg('return_home') == 'true', patrol_action=arg('patrol_action'),
                         mode=arg('mission'), zones=ParameterValue(arg('zones'), value_type=str))]))
    for before, after in zip(stages, stages[1:]+workers[:1]):
        actions.append(base.after_success(before, after))
    for before, after in zip(workers, workers[1:]):
        actions.append(RegisterEventHandler(OnProcessStart(target_action=before, on_start=[after])))
    return [*actions, stages[0]]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('box_seed', default_value='random', description='整数或 random'),
        DeclareLaunchArgument('box_count', default_value='random', description='0 至 9 或 random'),
        DeclareLaunchArgument('overhead', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('roadblock', default_value='off', choices=['off', 'brief', 'audit', 'carry']),
        DeclareLaunchArgument('mission', default_value='audit',
                              choices=['scene', 'audit', 'deliver', 'crossing', 'patrol']),
        DeclareLaunchArgument('traffic', default_value='timed', choices=['geometric', 'timed']),
        DeclareLaunchArgument('leader_delay', default_value='0.0'),
        DeclareLaunchArgument('online', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('tracking', default_value='rule', choices=['rule', 'mpc', 'ppo']),
        DeclareLaunchArgument('zones', default_value='A,B,C', description='每个分拣台一箱'),
        DeclareLaunchArgument('robots', default_value='3'),
        DeclareLaunchArgument('offer_seconds',default_value='0.0'),
        DeclareLaunchArgument('width', default_value='0'),
        DeclareLaunchArgument('sources', default_value=''),
        DeclareLaunchArgument('withdraw', default_value=''),
        DeclareLaunchArgument('fault_start', default_value='-1.0'),
        DeclareLaunchArgument('fault_duration', default_value='6.0'),
        DeclareLaunchArgument('return_home', default_value='false'),
        DeclareLaunchArgument('patrol_action', default_value='continue', choices=['continue','wait','return']),
        DeclareLaunchArgument('model',default_value=str(Path.home()/'tiago_course_ws/models/qwen2.5-0.5b')),
        DeclareLaunchArgument('instruction', default_value=''),
        OpaqueFunction(function=start),
    ])
