"""Learned YOLOv8 detections and RGB-D geometry, without simulator state inputs."""
import math
import threading
import time
import cv2
import numpy as np
import rclpy
from course_tiago.ros_io import frame


class Detector:
    def __init__(self,weights,dimensions):
        from ultralytics import YOLO
        self.model=YOLO(str(weights));self.dimensions=dimensions;self.lock=threading.Lock()
        self.latencies=[];self.calls=0

    def detect(self,io):
        if io.rgb is None or io.depth is None or io.camera is None:return []
        if time.monotonic()-min(io.rgb_received,io.depth_received)>1.:return []
        rgb_t=io.rgb_stamp.stamp.sec+io.rgb_stamp.stamp.nanosec/1e9
        depth_t=io.depth_stamp.stamp.sec+io.depth_stamp.stamp.nanosec/1e9
        if abs(rgb_t-depth_t)>.10:return []
        image,depth=io.rgb.copy(),io.depth.copy();header=io.depth_stamp
        transform=io.buffer.lookup_transform('course_map',header.frame_id,
          rclpy.time.Time.from_msg(header.stamp),timeout=rclpy.duration.Duration(seconds=.3)).transform
        tf=frame(transform.translation,transform.rotation)
        rotation=np.array([[tf.M[i,j] for j in range(3)] for i in range(3)])
        translation=np.array(list(tf.p));k=io.camera.k
        start=time.monotonic()
        with self.lock:prediction=self.model.predict(image,conf=.40,imgsz=640,device=0,verbose=False)[0]
        elapsed=time.monotonic()-start;self.calls+=1;self.latencies.append(elapsed)
        items=[]
        for box in prediction.boxes:
            label=prediction.names[int(box.cls.item())]
            if label not in self.dimensions:continue
            x1,y1,x2,y2=map(int,box.xyxy[0].tolist())
            x1,y1=max(0,x1),max(0,y1);x2,y2=min(image.shape[1],x2),min(image.shape[0],y2)
            if x2-x1<5 or y2-y1<5:continue
            rows,cols=np.mgrid[y1+1:y2-1,x1+1:x2-1];z=depth[rows,cols]
            valid=np.isfinite(z)&(z>.2)&(z<3.)
            z=z[valid];rows=rows[valid];cols=cols[valid]
            if len(z)<20:continue
            optical=np.stack(((cols-k[2])*z/k[0],(rows-k[5])*z/k[4],z),axis=1)
            points=optical@rotation.T+translation
            # Known picking surface height removes tabletop/background leakage.
            points=points[(points[:,2]>.752)&(points[:,2]<1.05)]
            if len(points)<20:continue
            median=np.median(points,axis=0)
            points=points[np.linalg.norm(points-median,axis=1)<.11]
            if len(points)<20:continue
            low,high=np.percentile(points,[3,97],axis=0);size=self.dimensions[label]
            center=(low+high)/2
            for axis in [0,1]:
                if high[axis]-low[axis]<size[axis]*.7:
                    center[axis]=(low[axis]+size[axis]/2 if translation[axis]<median[axis] else high[axis]-size[axis]/2)
            center[2]=.74+size[2]/2
            items.append({'class':label,'position':center.tolist(),'confidence':float(box.conf.item()),
              'bbox':[x1,y1,x2-x1,y2-y1],'frame':'course_map','image_stamp':depth_t,
              'inference_s':elapsed,'depth_points':len(points)})
        return items

    def stable(self,io,kind=None,timeout=15):
        end=time.monotonic()+timeout;samples={};last=None
        while time.monotonic()<end:
            try:items=self.detect(io)
            except Exception as exc:
                io.get_logger().warning(str(exc),throttle_duration_sec=3);items=[]
            for item in items:
                if kind and item['class']!=kind:continue
                if (item['class'],item['image_stamp'])==last:continue
                last=(item['class'],item['image_stamp']);samples.setdefault(item['class'],[]).append(item)
            valid=[]
            for label,values in samples.items():
                if len(values)<4:continue
                xyz=np.array([v['position'] for v in values[-4:]])
                if np.max(np.std(xyz,axis=0))<.015:
                    item=dict(values[-1],position=np.median(xyz,axis=0).tolist());valid.append(item)
            if valid:return valid
            time.sleep(.12)
        if kind:raise RuntimeError('No stable YOLO RGB-D observation of '+kind)
        return []
