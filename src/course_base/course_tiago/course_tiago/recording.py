"""Record actual simulation camera frames and task state as an H.264 dashboard."""
from pathlib import Path
import subprocess
import threading
import time

import cv2
import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class Recorder:
    def __init__(self, io, directory, cfg):
        import imageio_ffmpeg
        self.io=io;self.cfg=cfg;self.directory=Path(directory)
        self.directory.mkdir(parents=True,exist_ok=True)
        self.state='INITIALIZING';self.task='';self.overview=None;self.points=[]
        self.running=True;self.error=None;self.started=time.monotonic();self.frames=0
        self.subscription=io.create_subscription(Image,'/course/overview/image_raw',self.on_image,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE))
        self.log=(self.directory/'video_encoder.log').open('wb')
        self.process=subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(),'-y','-loglevel','warning',
            '-f','rawvideo','-vcodec','rawvideo','-pix_fmt','bgr24','-s','1280x720','-r','10','-i','-',
            '-an','-vcodec','libx264','-preset','veryfast','-crf','24','-pix_fmt','yuv420p',
            '-movflags','+faststart',str(self.directory/'simulation.mp4')],stdin=subprocess.PIPE,stderr=self.log)
        self.thread=threading.Thread(target=self.loop,daemon=True);self.thread.start()

    def on_image(self,message):
        self.overview=self.io.bridge.imgmsg_to_cv2(message,'bgr8').copy()

    def render(self):
        canvas=np.full((720,1280,3),24,dtype=np.uint8)
        if self.overview is not None:canvas[44:584,:960]=cv2.resize(self.overview,(960,540))
        if self.io.rgb is not None:canvas[44:284,960:]=cv2.resize(self.io.rgb,(320,240))
        elapsed=time.monotonic()-self.started
        cv2.putText(canvas,'TIAGo Visual Fetch & Delivery',(20,30),cv2.FONT_HERSHEY_SIMPLEX,.8,(240,240,240),2)
        for i,text in enumerate([f'TASK: {self.task}',f'STATE: {self.state}',f'Actual elapsed: {elapsed:.1f} s',
            'RGB-D | A* | MoveIt | idealized grasp constraint']):
            cv2.putText(canvas,text,(20,615+i*26),cv2.FONT_HERSHEY_SIMPLEX,.6,(220,230,230),1)
        x0,x1,y0,y1=self.cfg['bounds']
        project=lambda x,y:(int(970+(x-x0)/(x1-x0)*300),int(640-(y-y0)/(y1-y0)*330))
        for ox,oy,dx,dy in [*self.cfg['obstacles'],*[(*xy,*self.cfg['table_size'][:2]) for xy in self.cfg['tables'].values()]]:
            a=project(ox-dx/2,oy-dy/2);b=project(ox+dx/2,oy+dy/2)
            cv2.rectangle(canvas,a,b,(95,100,115),-1)
        if self.io.map_pose is not None:
            p=self.io.map_pose.pose.pose.position;self.points.append((p.x,p.y))
            if len(self.points)>1:
                cv2.polylines(canvas,[np.array([project(x,y) for x,y in self.points],dtype=np.int32)],False,(80,230,150),2)
            cv2.circle(canvas,project(p.x,p.y),8,(50,210,250),-1)
        cv2.putText(canvas,'Robot RGB-D camera',(976,304),cv2.FONT_HERSHEY_SIMPLEX,.5,(230,230,230),1)
        cv2.putText(canvas,'Odometry trace / known map',(970,670),cv2.FONT_HERSHEY_SIMPLEX,.43,(230,230,230),1)
        return canvas

    def loop(self):
        next_frame=time.monotonic()
        try:
            while self.running:
                frame=self.render()
                self.process.stdin.write(frame.tobytes());self.frames+=1
                next_frame+=.1
                time.sleep(max(0.,next_frame-time.monotonic()))
        except Exception as exc:
            self.error=str(exc)

    def snapshot(self,name):
        cv2.imwrite(str(self.directory/(name+'.jpg')),self.render())

    def close(self):
        self.running=False;self.thread.join(timeout=5)
        self.process.stdin.close()
        self.process.wait(timeout=30);self.log.close()
        if self.process.returncode:raise RuntimeError('Video encoder failed; inspect video_encoder.log')
