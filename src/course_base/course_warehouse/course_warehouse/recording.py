"""Actual shared-world camera and three robot views, with fleet state overlay."""
from pathlib import Path
import subprocess
import threading
import time
import cv2
import numpy as np
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import Image


class FleetRecorder:
    def __init__(self,ios,output,states):
        import imageio_ffmpeg
        self.ios=ios;self.states=states;self.output=Path(output);self.overview=None;self.running=True
        self.start=time.monotonic();self.error=None;self.frames=0
        io=next(iter(ios.values()))
        self.sub=io.create_subscription(Image,'/warehouse/overview/image_raw',
          lambda m:setattr(self,'overview',io.bridge.imgmsg_to_cv2(m,'bgr8').copy()),
          QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE))
        self.log=(self.output/'video_encoder.log').open('w')
        self.encoder=subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(),'-y','-loglevel','warning',
          '-f','rawvideo','-pix_fmt','bgr24','-s','1280x720','-r','10','-i','-',
          '-an','-c:v','libx264','-preset','veryfast','-crf','23','-pix_fmt','yuv420p',
          '-movflags','+faststart',str(self.output/'fleet_raw.mp4')],stdin=subprocess.PIPE,stderr=self.log)
        self.thread=threading.Thread(target=self.loop,daemon=True);self.thread.start()

    def render(self):
        image=np.full((720,1280,3),22,np.uint8)
        if self.overview is not None:image[44:584,:960]=cv2.resize(self.overview,(960,540))
        cv2.putText(image,'Cooperative Warehouse | 3 TIAGo arms | YOLOv8 + LLM',(15,30),0,.72,(245,245,245),2)
        for i,(name,io) in enumerate(self.ios.items()):
            if io.rgb is not None:image[44+i*180:224+i*180,960:]=cv2.resize(io.rgb,(320,180))
            cv2.putText(image,name,(970,65+i*180),0,.6,(0,255,255),2)
            cv2.putText(image,name+': '+str(self.states.get(name,'WAIT'))[:100],(18,610+i*28),0,.54,(220,240,230),1)
        cv2.putText(image,f'Actual wall time: {time.monotonic()-self.start:.1f}s | idealized grasp constraints',
          (18,705),0,.48,(210,210,210),1)
        return image

    def loop(self):
        next_frame=time.monotonic()
        try:
            while self.running:
                self.encoder.stdin.write(self.render().tobytes());self.frames+=1
                next_frame+=.1;time.sleep(max(0.,next_frame-time.monotonic()))
        except Exception as exc:self.error=str(exc)

    def snapshot(self,name):cv2.imwrite(str(self.output/(name+'.jpg')),self.render())

    def close(self):
        self.running=False;self.thread.join(5);self.encoder.stdin.close();self.encoder.wait(30);self.log.close()
        if self.encoder.returncode:self.error='H.264 encoder failed'
