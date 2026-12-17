"""Render a captioned cut of the recorded ROS/Gazebo demonstrations."""
import argparse
import bisect
from functools import lru_cache
import json
import math
from pathlib import Path
import shutil
import subprocess
from PIL import Image, ImageDraw, ImageFont

BG='#0c1825'
PANEL='#142738'
WHITE='#f5f7fa'
MUTE='#b3c6d5'
MINT='#6be1bd'
GOLD='#ffbc62'
COLORS=['#75b8ff',MINT,'#efa2fc']
FPS=15


@lru_cache(maxsize=60)
def font(size,bold):
    path='/usr/share/fonts/opentype/noto/NotoSansCJK-'+('Bold' if bold else 'Regular')+'.ttc'
    return ImageFont.truetype(path,size,index=2)


def text(draw,x,y,label,size,color=WHITE,bold=False,anchor='lm'):
    face=font(size,bold)
    w=face.getlength(label)
    if anchor=='lm':
        assert x+w<=1279,(x,label,w)
    draw.text((x,y),label,font=face,fill=color,anchor=anchor)


def rows(path):
    return [json.loads(s) for s in path.read_text().splitlines()]


class Trial:
    def __init__(self,folder):
        self.root=next(folder.glob('*/mission'))
        self.events=rows(self.root/'events.jsonl')
        self.tracks=rows(self.root/'poses.jsonl')
        self.files={}
        for view in (folder/'footage').glob('*'):
            self.files[view.name]=sorted((float(p.stem),p) for p in view.glob('*.jpg'))

    def event(self,phase,robot=None):
        return next(e for e in self.events if e['phase']==phase and
                    (not robot or e.get('robot')==robot))

    def seconds(self,phase,robot=None):
        return self.event(phase,robot)['sim_s']

    def photo(self,view,t):
        frames=self.files[view]
        idx=bisect.bisect_left(frames,(t,))
        stamp,path=min(frames[max(0,idx-1):idx+1],key=lambda v:abs(v[0]-t))
        assert abs(stamp-t)<.65,(path,t)
        return Image.open(path).convert('RGB')


def track(trial,stamp):
    image=Image.new('RGB',(896,504),PANEL)
    d=ImageDraw.Draw(image)
    def point(x,y):
        return 448+41*x,248-30*y
    for i in range(-9,10):
        d.line([point(i,-7.5),point(i,7.5)],fill='#20394a')
    for j in range(-7,8):
        d.line([point(-9.5,j),point(9.5,j)],fill='#20394a')
    for j,y in enumerate([4,0,-4]):
        for i,x in enumerate([-6.4,-2.4,2,6.4]):
            u,v=point(x,y)
            d.rounded_rectangle([u-32,v-23,u+32,v+23],5,fill='#335168' if i else '#496353')
            text(d,u,v,str(3*j+i) if i else 'CBA'[j],21,WHITE,True,'mm')
    for i,col in enumerate(COLORS):
        robot='robot'+str(i+1)
        pts=[point(x,y) for t,r,x,y,_ in trial.tracks if r==robot and t<=stamp]
        if not pts:
            continue
        if len(pts)>1:
            d.line(pts,fill=col,width=4)
        u,v=pts[-1]
        d.ellipse([u-16,v-16,u+16,v+16],fill=col,outline=WHITE,width=2)
        text(d,u,v,str(i+1),18,BG,True,'mm')
    return image


def chart(stats,p):
    im=Image.new('RGB',(896,504),PANEL)
    d=ImageDraw.Draw(im)
    text(d,45,55,'三车路口通行时间',31,WHITE,True)
    text(d,45,106,'每组 3 轮均值   /   仿真秒   /   越短越好',19,MUTE)
    for i,(k,name) in enumerate([('rule','规则'),('mpc','MPC'),('ppo','PPO')]):
        y=195+i*96
        text(d,44,y,name,24,WHITE,True)
        duration=stats[k]['mean_duration']
        d.rounded_rectangle((152,y-17,734,y+17),5,fill='#284457')
        w=max(2,round(582*duration/75*min(1,p*3)))
        d.rounded_rectangle((152,y-17,152+w,y+17),4,fill=COLORS[i])
        text(d,765,y,f'{duration:.2f}',23,COLORS[i],True)
    return im


def chapters(q,h,patrol,stats):
    lifted=h.seconds('CARRY','robot1')
    pick=h.seconds('PICK','robot1')
    info=json.loads((q.root.parent/'evaluation/metrics.json').read_text())
    assert info['passed'] and q.event('ASSIGNED')['orders']['robot3']==['shelf5','A']
    assert h.event('HANDOFF')['successor']=='robot1'
    return [
        (10,'三车协同仓储','任务全景','wide',q,12,40,
         ['3 台 TIAGo','9 个货架','3 个分拣台'],
         ['收到一条中文订单后，三台车要自己找到纸箱。','这轮仓库布局固定，货物出现在随机货架上。']),
        (12,'先读懂订单','Qwen 2.5 · 本地解析','order',q,0,0,
         ['判定任务类型','核对数量和台位','确认后启动仿真'],
         ['用户只给出目的地，取货位置留给机器人判断。','模型首次误判为查找，复核配送部分后才派车。']),
        (20,'分区盘点','Gazebo · 全景','wide',q,15,132,
         ['1 号车   7 → 4 → 1','2 号车   8 → 5 → 2','3 号车   3 → 6 → 9'],
         ['调度器计算转弯、直行与停车的代价。','动态规划划分九个货架，尽量缩短最慢一台车的用时。','每台车到站停车，再用自己的相机检查货架。']),
        (13,'相机确认库存','车载 RGB-D · 5 号架','vision',q,0,1,
         ['YOLO 检测纸箱','深度点云定位','多帧一致才入库'],
         ['取四帧同步图像，至少三帧检测结果要吻合。','未检测到纸箱时，还要确认能看清层板才能判空。']),
        (15,'根据库存派车','ROS 2 · 定位轨迹回放','track',q,134,190,
         ['1 号车   1 号架 → C','2 号车   2 号架 → B','3 号车   5 号架 → A'],
         ['盘点找到三箱货物。每辆车和每个有货架只能分配一次。','可视图和 A* 计算路线，时间窗预约管理通行冲突。']),
        (15,'退出后移交','移交实验 · 定位轨迹回放','track',h,h.seconds('HANDOFF'),pick,
         ['2 号车退出本轮配送','1 号车接单','5 号架 → A 区'],
         ['另一次实验中，模拟一台车在取货出发前退出。','保留原订单，重新计算可用车辆的行程代价。']),
        (33,'机械臂取货','移交实验 · 5 号架近景','pick5',h,pick-5,lifted+9,
         ['视觉复核','MoveIt 规划抓取','夹持并抬升'],
         ['1 号车到达 5 号架，再次测量箱子的位置。','MoveIt 在货架、层板和箱体约束下规划机械臂运动。','夹爪闭合且位置满足条件后，仿真用固定约束保持抓取。','确认离架后，机械臂收至搬运姿态。']),
        (14,'带货行驶','中文订单 · Gazebo 全景','wide',q,241,274,
         ['车载激光定位','实时复核通行许可','失去许可就停车'],
         ['回到中文订单实验，画面左侧是三个交付台。','车辆持续更新位置，调度器逐步释放走过的通道。']),
        (26,'在 B 区放箱','中文订单 · B 区近景','dropB',q,263,309,
         ['对准台面','释放纸箱','撤离并收臂'],
         ['2 号车将 2 号架上的纸箱送到 B 区。','机械臂下降并打开夹爪，纸箱落在台面上。','原地复核箱体位置，再把纸箱作为障碍物加入规划场景。','收臂完成后验证落点，这一箱的水平误差为 7 毫米。']),
        (14,'中断与恢复','巡逻实验 · 定位轨迹回放','track',patrol,12,32,
         ['位姿中断 6 秒','车队停止通行','恢复后沿原路线继续'],
         ['巡逻实验中，调度器暂时收不到 2 号车的位姿。','约 0.6 秒后暂停通行。恢复位置更新后，车队继续执行任务。']),
        (12,'巡逻与返航','巡逻实验 · 定位轨迹回放','track',patrol,136,228,
         ['上报 3 个目标','接收中文“继续”','3 台车返回起点'],
         ['报告包含类别、地图坐标与时间。操作员可以选择继续或返航。','这次走完九个货架后自动返航，三台车都已停稳。']),
        (16,'局部控制器对照','路口实验 · 独立测试','chart',stats,0,1,
         ['保持相同起点与目标','仅切换前进控制器','PPO 用时最短'],
         ['PPO 学习的是路段前进速度和转向，不负责分配订单。','每种方法各跑三次，PPO 平均比规则控制少用 5.74 秒。','这项比较只覆盖路口，完整配送还受机械臂动作时间影响。']),
        (12,'三单验收','中文订单 · Gazebo 全景','wide',q,320,375,
         [f"总用时   {info['total_sim_s']} 秒",'3 箱全部交付','车间与静态碰撞均为 0'],
         ['交付结果通过独立日志核对，三箱的水平误差为 2 至 10 毫米。','从盘点开始计时，三台车完成了查找、抓取、搬运与放置。'])
    ]
def info_image(mode,trial,p):
    im=Image.new('RGB',(896,504),PANEL)
    d=ImageDraw.Draw(im)
    if mode=='order':
        text(d,46,61,'操作台     /     中文任务',20,MINT,True)
        text(d,46,145,'“检查仓库中的所有货架，找到三个纸箱，',33,WHITE,True)
        text(d,46,203,'  分别送往 A、B、C 区。”',33,WHITE,True)
        d.line((46,274,850,274),fill='#395567',width=2)
        receipt=json.loads((trial.root.parent/'semantic.json').read_text())
        for i,(title,key) in enumerate([('任务','配送'),('分拣台','A   B   C'),('模型耗时',f"{receipt['elapsed_s']:.1f} 秒")]):
            if p>.23+i*.14:
                text(d,46+i*280,334,title,21,MUTE)
                text(d,46+i*280,400,key,34,MINT,True)
    else:
        files=next((trial.root/'robot2').glob('shelf5_*/detection.png')).parent
        photo=Image.open(files/('camera.png' if p<.32 else 'detection.png')).convert('RGB')
        photo.thumbnail((646,472),Image.LANCZOS)
        if photo.width<580:
            photo=photo.resize((580,int(photo.height*580/photo.width)))
        im.paste(photo,(18,(504-photo.height)//2))
        x=18+photo.width+20
        observation=next(e for e in trial.events if e['phase']=='OBSERVED' and e['station']=='shelf5')
        text(d,x,76,'第 5 号货架',24,MINT,True)
        text(d,x,147,'原始图像' if p<.32 else '纸箱已确认',22,WHITE,True)
        if p>=.32:
            text(d,x,216,'地图坐标  /  m',18,MUTE)
            for i,(key,value) in enumerate(zip('XYZ',observation['position'])):
                text(d,x,270+44*i,f'{key}    {value:.3f}',21)
            text(d,x,433,f"置信度   {observation['confidence']:.1%}",19,GOLD)
    return im


def render(segment,index,progress,elapsed,length):
    duration,title,source,mode,trial,a,b,notes,captions=segment
    t=a+(b-a)*progress
    im=Image.new('RGB',(1280,720),BG)
    d=ImageDraw.Draw(im)
    text(d,32,46,f'{index:02d}',28,MINT,True)
    text(d,95,45,title,32,WHITE,True)
    text(d,1245,44,'TIAGo    /    ROS 2    /    仓储协同',19,MUTE,False,'rm')
    if mode=='chart':
        view=chart(trial,progress)
    elif mode=='track':
        view=track(trial,t)
    elif mode in ('order','vision'):
        view=info_image(mode,trial,progress)
    else:
        view=trial.photo(mode,t).resize((896,504),Image.BILINEAR)
    im.paste(view,(32,89))
    d.rectangle([946,89,1248,593],fill=PANEL)
    text(d,970,131,source,18,MINT,True)
    if b>1:
        text(d,970,180,f'{t:05.1f} s',29,WHITE,True)
        text(d,1224,182,f'{(b-a)/duration:.1f}×',19,GOLD,True,'rm')
    else:
        text(d,970,180,'记录摘选',24,WHITE,True)
    for j,note in enumerate(notes):
        y=244+j*102
        d.line([970,y,1225,y],fill='#335168')
        text(d,972,y+25,f'0{j+1}',15,GOLD if progress>=j/3 else MUTE,True)
        text(d,972,y+65,note,19,WHITE,True)
    line=captions[min(int(progress*len(captions)),len(captions)-1)]
    text(d,640,647,line,26,WHITE,False,'mm')
    d.rectangle([32,697,1248,701],fill='#2a4357')
    d.rectangle([32,697,32+1216*elapsed/length,701],fill=MINT)
    return im


def main():
    cli=argparse.ArgumentParser()
    for arg in ('order','handoff','patrol','stats','output'):
        cli.add_argument(arg,type=Path)
    cli.add_argument('--preview',action='store_true')
    opts=cli.parse_args()
    cuts=chapters(Trial(opts.order),Trial(opts.handoff),Trial(opts.patrol),
                  json.loads(opts.stats.read_text())['stats'])
    total=sum(seg[0] for seg in cuts)
    print('seconds',total,flush=True)
    encoder=shutil.which('ffmpeg') or next((Path.home()/'tiago_course_ws/python/imageio_ffmpeg/binaries').glob('ffmpeg-linux*'))
    preview=opts.output.parent/'preview'
    preview.mkdir(exist_ok=True,parents=True)
    if not opts.preview:
        process=subprocess.Popen([str(encoder),'-loglevel','error','-y','-f','rawvideo',
          '-pix_fmt','rgb24','-s','1280x720','-r',str(FPS),'-i','-','-an',
          '-c:v','libx264','-threads','4','-crf','18','-preset','veryfast',
          '-pix_fmt','yuv420p','-movflags','+faststart',str(opts.output)],stdin=subprocess.PIPE)
    elapsed=0
    for i,seg in enumerate(cuts,1):
        print(i,seg[1],flush=True)
        frames=seg[0]*FPS
        for j in ([0,frames*2//3,frames-1] if opts.preview else range(frames)):
            image=render(seg,i,j/frames,elapsed+j/FPS,total)
            if j==frames*2//3:
                image.save(preview/f'{i:02}.jpg',quality=94)
            if not opts.preview:
                process.stdin.write(image.tobytes())
        elapsed+=seg[0]
    if not opts.preview:
        process.stdin.close()
        if process.wait():
            raise RuntimeError('Encoding failed')


if __name__=='__main__':
    main()
