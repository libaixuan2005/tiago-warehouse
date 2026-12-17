"""Adapt upstream URDF/controller configuration in memory, preserving PAL files."""
from pathlib import Path
import xml.etree.ElementTree as E
import yaml
import xacro
from ament_index_python.packages import get_package_share_directory as share

HOME=[.50,-1.34,-.48,1.94,-1.49,1.37,0.]


def controllers(namespace,path):
    data={f'/{namespace}/controller_manager':{'ros__parameters':{'update_rate':100,'use_sim_time':True}}}
    manager=data[f'/{namespace}/controller_manager']['ros__parameters']
    sources={
      'joint_state_broadcaster':('tiago_controller_configuration','joint_state_broadcaster.yaml'),
      'mobile_base_controller':('pmb2_controller_configuration','mobile_base_controller.yaml'),
      **{c:('tiago_controller_configuration',c+'.yaml') for c in ['arm_controller','torso_controller','head_controller']}}
    for name,(package,file) in sources.items():
        cfg=yaml.safe_load((Path(share(package))/'config'/file).read_text())
        params=next(iter(cfg.values()))['ros__parameters']
        manager[name]={'type':params.pop('type')}
        if name=='mobile_base_controller':
            params.update(enable_odom_tf=True,odom_frame_id='odom',tf_frame_prefix_enable=False)
        data[f'/{namespace}/{name}']={'ros__parameters':params}
    manager['gripper_controller']={'type':'joint_trajectory_controller/JointTrajectoryController'}
    data[f'/{namespace}/gripper_controller']={'ros__parameters':{
      'joints':['gripper_left_finger_joint','gripper_right_finger_joint'],
      'command_interfaces':['position'],'state_interfaces':['position'],
      'constraints':{'goal_time':1.,'stopped_velocity_tolerance':5.}}}
    Path(path).write_text(yaml.safe_dump(data))


def description(namespace,controller_file):
    path=Path(share('tiago_description'))/'robots/tiago.urdf.xacro'
    root=E.fromstring(xacro.process_file(str(path),mappings={
      'arm_type':'tiago-arm','end_effector':'pal-gripper','is_public_sim':'true',
      'use_sim_time':'true','namespace':namespace,'is_multiple':'true'}).toxml())
    # All frame names stay local. TF topics, sensors, and ros2_control are isolated.
    for parent in root.iter():
        for plugin in list(parent.findall('plugin')):
            if plugin.get('filename')=='libgazebo_world_odometry.so':parent.remove(plugin)
    for plugin in root.findall('.//plugin'):
        if not plugin.get('filename'):continue
        ros=plugin.find('ros')
        if ros is None:ros=E.SubElement(plugin,'ros')
        ns=ros.find('namespace')
        if ns is None:ns=E.SubElement(ros,'namespace')
        ns.text='/'+namespace
        # Humble gazebo_ros2_control mutates process-global ROS arguments. A local
        # __ns rule must override the previous model's global namespace.
        E.SubElement(ros,'remapping').text='__ns:=/'+namespace
        for topic in ['tf','tf_static']:
            E.SubElement(ros,'remapping').text=f'/{topic}:=/{namespace}/{topic}'
        if plugin.get('filename')=='libgazebo_ros2_control.so':
            plugin.find('parameters').text=str(controller_file)
            E.SubElement(plugin,'robot_param_node').text=f'/{namespace}/robot_state_publisher'
    for sensor in root.findall('.//sensor'):
        rate=sensor.find('update_rate')
        if rate is not None:rate.text='10' if sensor.get('type') in ['depth','camera'] else '15'
    positions={'torso_lift_joint':.15,'head_1_joint':0.,'head_2_joint':-.65,
      **dict(zip([f'arm_{i}_joint' for i in range(1,8)],HOME)),
      'gripper_left_finger_joint':.045,'gripper_right_finger_joint':.045}
    for joint in root.findall('.//ros2_control/joint'):
        if joint.get('name') in positions:
            state=joint.find("state_interface[@name='position']")
            if state is not None:E.SubElement(state,'param',name='initial_value').text=str(positions[joint.get('name')])
    E.indent(root)
    return E.tostring(root,encoding='unicode')
