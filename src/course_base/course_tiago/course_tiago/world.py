"""Generate the local primitive-only world; no online model assets required."""
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml


def sub(parent, tag, value=None, **attrs):
    child = ET.SubElement(parent, tag, attrs)
    if value is not None:
        child.text = str(value)
    return child


def add_box(world, name, xyz, size, color, static=True, mass=.04):
    model = sub(world, 'model', name=name)
    sub(model, 'static', str(static).lower())
    sub(model, 'pose', ' '.join(map(str, [*xyz, 0, 0, 0])))
    link = sub(model, 'link', name='link')
    if not static:
        inertial = sub(link, 'inertial')
        sub(inertial, 'mass', mass)
        inertia = sub(inertial, 'inertia')
        a, b, c = size
        for key, value in [('ixx', mass*(b*b+c*c)/12), ('iyy', mass*(a*a+c*c)/12),
                           ('izz', mass*(a*a+b*b)/12), ('ixy', 0), ('ixz', 0), ('iyz', 0)]:
            sub(inertia, key, value)
    collision = sub(link, 'collision', name='collision')
    sub(sub(sub(collision, 'geometry'), 'box'), 'size', ' '.join(map(str, size)))
    ode = sub(sub(sub(collision, 'surface'), 'friction'), 'ode')
    sub(ode, 'mu', 2.0); sub(ode, 'mu2', 2.0)
    visual = sub(link, 'visual', name='visual')
    sub(sub(sub(visual, 'geometry'), 'box'), 'size', ' '.join(map(str, size)))
    material = sub(visual, 'material')
    sub(material, 'ambient', color); sub(material, 'diffuse', color)
    return model


def generate(config, destination, missing_color=None):
    cfg = yaml.safe_load(Path(config).read_text())
    root = ET.Element('sdf', version='1.6')
    world = sub(root, 'world', name='default')
    sub(world, 'gravity', '0 0 -9.81')
    physics = sub(world, 'physics', name='ode', type='ode')
    sub(physics, 'max_step_size', .001); sub(physics, 'real_time_update_rate', 1000)
    solver = sub(sub(physics, 'ode'), 'solver')
    sub(solver, 'type', 'quick'); sub(solver, 'iters', 80)
    scene = sub(world, 'scene'); sub(scene, 'ambient', '0.6 0.6 0.6 1')
    sub(scene, 'background', '0.82 0.86 0.9 1'); sub(scene, 'shadows', 'false')
    light = sub(world, 'light', name='sun', type='directional')
    sub(light, 'pose', '0 0 5 0 0 0'); sub(light, 'diffuse', '0.9 0.9 0.9 1')
    sub(light, 'direction', '-0.3 0.2 -1')
    add_box(world, 'floor', (0, 1.2, -.05), (8, 8, .1), '.55 .56 .59 1')
    for name, (x,y) in cfg['tables'].items():
        h = cfg['table_height']; dx,dy,dz = cfg['table_size']
        add_box(world, name+'_table', (x,y,h-dz/2), (dx,dy,dz), '.55 .38 .22 1')
        for i,(sx,sy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):
            add_box(world, f'{name}_leg_{i}', (x+sx*(dx/2-.04), y+sy*(dy/2-.04), (h-dz)/2),
                    (.04,.04,h-dz), '.30 .31 .33 1')
    colors = {'red': '.9 .03 .03 1', 'green': '.03 .75 .04 1', 'blue': '.03 .12 .95 1'}
    for name,(x,y) in cfg['blocks'].items():
        if name==missing_color:continue
        add_box(world, name+'_block', (x,y,cfg['table_height']+cfg['block_size'][2]/2+.003),
                cfg['block_size'], colors[name], static=False)
    for i,(x,y,dx,dy) in enumerate(cfg['obstacles']):
        add_box(world, f'obstacle_{i}', (x,y,.35), (dx,dy,.7), '.75 .55 .12 1')
    for name,(x,y,z) in cfg['destinations'].items():
        add_box(world, 'zone_'+name, (x,y,cfg['table_height']+.0005), (.18,.18,.001),
                '.9 .8 .3 1' if name=='A' else '.3 .85 .85 1')
    plugin = sub(world, 'plugin', name='course_sim_state', filename='libgazebo_ros_state.so')
    sub(sub(plugin, 'ros'), 'namespace', '/course_sim'); sub(plugin, 'update_rate', 30)
    plugin = sub(world, 'plugin', name='course_grasp', filename='libcourse_grasp_plugin.so')
    sub(sub(plugin, 'ros'), 'namespace', '/course_sim')
    model = sub(world, 'model', name='overview_camera')
    sub(model, 'static', 'true'); sub(model, 'pose', '3.5 -3.0 3.0 0 0.52 2.20')
    sensor = sub(sub(model, 'link', name='link'), 'sensor', name='overview', type='camera')
    sub(sensor, 'always_on', 'true'); sub(sensor, 'update_rate', 10)
    camera = sub(sensor, 'camera'); sub(camera, 'horizontal_fov', 1.15)
    image = sub(camera, 'image'); sub(image, 'width', 960); sub(image, 'height', 540)
    sub(image, 'format', 'R8G8B8'); clip=sub(camera, 'clip'); sub(clip,'near',.1); sub(clip,'far',30)
    plugin = sub(sensor,'plugin',name='overview_ros',filename='libgazebo_ros_camera.so')
    ros=sub(plugin,'ros'); sub(ros,'namespace','/course')
    sub(ros,'remapping','image_raw:=overview/image_raw'); sub(ros,'remapping','camera_info:=overview/camera_info')
    sub(plugin,'camera_name','overview'); sub(plugin,'frame_name','overview_optical_frame')
    gui=sub(world,'gui'); camera=sub(gui,'camera',name='user_camera')
    sub(camera,'pose','3.5 -3.0 3.0 0 0.52 2.20')
    ET.indent(root)
    Path(destination).parent.mkdir(parents=True,exist_ok=True)
    ET.ElementTree(root).write(destination,encoding='unicode',xml_declaration=True)
    return cfg
