"""Warehouse geometry and randomized stock. Stock manifests are evaluation-only."""
import json
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
import yaml
from course_tiago.world import sub,add_box


def cylinder_visual(link,name,radius,length,offset,color):
    v=sub(link,'visual',name=name);sub(v,'pose',f'0 0 {offset} 0 0 0')
    g=sub(sub(v,'geometry'),'cylinder');sub(g,'radius',radius);sub(g,'length',length)
    material=sub(v,'material');sub(material,'ambient',color);sub(material,'diffuse',color)


def add_item(world,name,kind,xyz,dimensions,color):
    model=add_box(world,name,xyz,dimensions,color,False,.04)
    link=model.find('link')
    if kind!='box':
        for g in link.findall('.//geometry'):
            g.clear();c=sub(g,'cylinder');sub(c,'radius',dimensions[0]/2);sub(c,'length',dimensions[2])
        link.remove(link.find('visual'))
        if kind=='bottle':
            cylinder_visual(link,'body',.0275,.08,-.02,color)
            cylinder_visual(link,'neck',.012,.035,.0375,color)
            cylinder_visual(link,'cap',.013,.005,.0575,'.92 .92 .94 1')
            cylinder_visual(link,'label',.0278,.03,-.02,'.93 .93 .88 1')
        else:
            cylinder_visual(link,'body',.03,.08,0,color)
            cylinder_visual(link,'top',.0303,.002,.039,'.7 .72 .73 1')
            cylinder_visual(link,'label',.0302,.04,0,'.92 .9 .79 1')
    else:
        v=sub(link,'visual',name='tape');sub(v,'pose','0 0 .0402 0 0 0')
        sub(sub(sub(v,'geometry'),'box'),'size','.014 .06 .0005')
        mat=sub(v,'material');sub(mat,'ambient','.88 .77 .5 1');sub(mat,'diffuse','.88 .77 .5 1')
    return model


def camera(world,name,pose,topic,width=1280,height=720,rate=10):
    model=sub(world,'model',name=name);sub(model,'static','true');sub(model,'pose',pose)
    sensor=sub(sub(model,'link',name='link'),'sensor',name=name,type='camera')
    sub(sensor,'always_on','true');sub(sensor,'update_rate',rate)
    c=sub(sensor,'camera');sub(c,'horizontal_fov',1.12)
    im=sub(c,'image');sub(im,'width',width);sub(im,'height',height);sub(im,'format','R8G8B8')
    clip=sub(c,'clip');sub(clip,'near',.1);sub(clip,'far',40)
    plugin=sub(sensor,'plugin',name=name+'_ros',filename='libgazebo_ros_camera.so')
    ros=sub(plugin,'ros');sub(ros,'namespace','/warehouse')
    sub(ros,'remapping',name+'/image_raw:='+topic);sub(ros,'remapping',name+'/camera_info:='+topic+'_info')
    sub(plugin,'camera_name',name);sub(plugin,'frame_name',name+'_optical')


def rectangles(cfg):
    dx,dy,_=cfg['table_size']
    return [*[(*xy,dx,dy) for xy in [*cfg['shelves'].values(),*cfg['packing'].values()]],
      *cfg['obstacles']]


def generate(config,output,seed=42,robots=3,missing=None):
    cfg=yaml.safe_load(Path(config).read_text());rng=np.random.default_rng(seed)
    root=E.Element('sdf',version='1.6');world=sub(root,'world',name='default')
    sub(world,'gravity','0 0 -9.81')
    physics=sub(world,'physics',name='ode',type='ode')
    sub(physics,'max_step_size',.001);sub(physics,'real_time_update_rate',1000)
    solver=sub(sub(physics,'ode'),'solver');sub(solver,'iters',60)
    scene=sub(world,'scene');sub(scene,'ambient','.65 .65 .65 1');sub(scene,'background','.75 .80 .86 1');sub(scene,'shadows','false')
    sun=sub(world,'light',name='sun',type='directional');sub(sun,'pose','0 0 6 0 0 0')
    sub(sun,'diffuse','.9 .9 .9 1');sub(sun,'direction','-.3 .2 -1')
    add_box(world,'warehouse_floor',(-.65,0,-.05),(7.5,8.2,.1),'.48 .51 .55 1')
    dx,dy,dz=cfg['table_size'];h=cfg['table_height']
    for name,xy in [*cfg['shelves'].items(),*cfg['packing'].items()]:
        x,y=xy
        add_box(world,name+'_deck',(x,y,h-dz/2),(dx,dy,dz),'.55 .43 .28 1')
        for i,(sx,sy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):
            height=1.65 if name.startswith('shelf') else h-dz
            add_box(world,name+f'_post_{i}',(x+sx*(dx/2-.04),y+sy*(dy/2-.04),height/2),(.04,.04,height),'.18 .3 .42 1')
        if name.startswith('shelf'):
            add_box(world,name+'_bottom',(x,y,.20),(dx,dy,.035),'.48 .39 .29 1')
            add_box(world,name+'_upper',(x,y,1.63),(dx,dy,.035),'.48 .39 .29 1')
            add_box(world,name+'_back',(x+dx/2-.012,y,.82),(.024,dy,1.64),'.36 .42 .49 1')
        else:
            color={'A':'.85 .65 .12 1','B':'.1 .72 .75 1','C':'.65 .3 .8 1'}[name]
            add_box(world,'packing_zone_'+name,(x-.29,y,h+.0005),(.20,.20,.001),color)
    # Known static walls provide laser features; item poses never enter runtime planning.
    for name,(x,y,sx,sy) in {
      'north':(-.65,3.75,7.5,.06),'south':(-.65,-3.75,7.5,.06),
      'west':(-4.25,0,.06,7.5),'east':(2.95,0,.06,7.5)}.items():
        add_box(world,'wall_'+name,(x,y,.5),(sx,sy,1.),'.65 .69 .72 1')
    kinds=['bottle','can','box','bottle'];rng.shuffle(kinds);manifest=[]
    palette=['.12 .35 .72 1','.75 .18 .12 1','.15 .62 .30 1','.72 .56 .15 1']
    for i,((shelf,(x,y)),kind) in enumerate(zip(cfg['shelves'].items(),kinds)):
        if kind==missing:continue
        dimensions=cfg['item_dimensions'][kind]
        xyz=[x-.29+float(rng.uniform(-.025,.025)),y+float(rng.uniform(-.16,.16)),h+dimensions[2]/2+.003]
        name=f'stock_{i}';add_item(world,name,kind,xyz,dimensions,palette[i])
        manifest.append({'model':name,'class':kind,'shelf':shelf,'initial':xyz,'dimensions':dimensions})
    state=sub(world,'plugin',name='warehouse_state',filename='libgazebo_ros_state.so')
    sub(sub(state,'ros'),'namespace','/warehouse_sim');sub(state,'update_rate',20)
    latch=sub(world,'plugin',name='warehouse_grasp',filename='libwarehouse_grasp_plugin.so')
    sub(sub(latch,'ros'),'namespace','/warehouse_sim')
    sub(latch,'robots',','.join(list(cfg['robots'])[:robots]))
    camera(world,'overview','5.0 -7.0 7.0 0 .62 2.15','overview/image_raw')
    gui=sub(world,'gui');sub(sub(gui,'camera',name='user_camera'),'pose','5.0 -7.0 7.0 0 .62 2.15')
    E.indent(root);output=Path(output);output.parent.mkdir(parents=True,exist_ok=True)
    E.ElementTree(root).write(output,encoding='unicode',xml_declaration=True)
    (output.parent/'stock_truth.json').write_text(json.dumps({'seed':seed,'objects':manifest},indent=2))
    return cfg
