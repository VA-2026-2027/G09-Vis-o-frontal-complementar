"""Visualisation node: subscribes to perception results and draws them.

Processing (perception.py) and representation (this node) are separate, as
recommended in the course evaluation guide. This node never computes lanes or
detections; it only pairs them with the source image by timestamp and
publishes:
  /visualization/camera_front/annotated/compressed  image with pixel lanes and boxes
  /visualization/camera_front/local_map/compressed  2D top view of the metric lane path
Optionally saves the annotated frames to `save_dir` (e.g. /data/annotated).
"""
import os
import time
from collections import OrderedDict
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from nav_msgs.msg import Path
from std_msgs.msg import Float32MultiArray
from vision_msgs.msg import Detection2DArray
from g9.overlay import decode_pixel_lanes,draw_overlay


def key(stamp):return f"{stamp.sec}_{stamp.nanosec:09d}"


def boxes_from(msg):
    out=[]
    for d in msg.detections:
        w,h=d.bbox.size_x,d.bbox.size_y
        x=d.bbox.center.position.x-w/2;y=d.bbox.center.position.y-h/2
        label,score=(d.results[0].hypothesis.class_id,d.results[0].hypothesis.score) if d.results else ("?",0.0)
        out.append((x,y,w,h,label,score))
    return out


def local_map(points,size=(400,300),x_max=25.0,y_half=6.0):
    """Top view in base_link: x forward (up in the image), y left."""
    h,w=size;canvas=np.full((h,w,3),30,np.uint8)
    for metres in range(5,int(x_max)+1,5):
        v=int(h-metres/x_max*h);cv2.line(canvas,(0,v),(w,v),(70,70,70),1)
        cv2.putText(canvas,f"{metres} m",(4,v-3),cv2.FONT_HERSHEY_SIMPLEX,.4,(150,150,150),1)
    cv2.line(canvas,(w//2,0),(w//2,h),(70,70,70),1)
    cv2.rectangle(canvas,(w//2-10,h-20),(w//2+10,h-1),(200,200,200),-1)
    if points:
        pix=[(int(w/2-y/y_half*w/2),int(h-x/x_max*h)) for x,y in points]
        cv2.polylines(canvas,[np.array(pix,np.int32)],False,(0,255,0),2)
        text="trajetoria da faixa (base_link)"
    else:
        text="sem faixa metrica (calibracao/TF em falta)"
    cv2.putText(canvas,text,(6,16),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,0) if points else (0,160,255),1)
    return canvas


class Visualiser(Node):
    def __init__(self):
        super().__init__("g9_visualiser")
        def param(name,default):return self.declare_parameter(name,default).value
        prefix=param("camera_prefix",os.getenv("CAMERA_NAMESPACE","/sensors/camera_front"))
        self.save_dir=param("save_dir","")
        self.wait=float(param("wait_s",.3)) # time for results of a frame to arrive
        if self.save_dir:os.makedirs(self.save_dir,exist_ok=True)
        self.images=OrderedDict();self.lanes={};self.detections=OrderedDict();self.metric={}
        self.create_subscription(CompressedImage,prefix+"/image_raw/compressed",self.on_image,qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray,"/perception/camera_front/lane_pixels",self.on_lanes,10)
        self.create_subscription(Detection2DArray,"/perception/camera_front/detections",self.on_detections,10)
        self.create_subscription(Path,"/perception/camera_front/lane_path",self.on_path,10)
        self.annotated=self.create_publisher(CompressedImage,"/visualization/camera_front/annotated/compressed",10)
        self.map_pub=self.create_publisher(CompressedImage,"/visualization/camera_front/local_map/compressed",10)
        self.create_timer(.05,self.flush)

    def on_image(self,msg):
        self.images[key(msg.header.stamp)]=(msg,time.monotonic())
        while len(self.images)>60:self.images.popitem(last=False)

    def on_lanes(self,msg):
        if msg.layout.dim:self.lanes[msg.layout.dim[0].label]=decode_pixel_lanes(msg.data)

    def on_detections(self,msg):
        self.detections[key(msg.header.stamp)]=boxes_from(msg)
        while len(self.detections)>30:self.detections.popitem(last=False)

    def on_path(self,msg):
        points=[(p.pose.position.x,p.pose.position.y) for p in msg.poses]
        self.metric[key(msg.header.stamp)]=bool(points)
        ok,data=cv2.imencode(".jpg",local_map(points))
        if ok:
            out=CompressedImage();out.header=msg.header;out.format="jpeg";out.data=data.tobytes();self.map_pub.publish(out)

    def latest_boxes(self,k):
        """Boxes of this frame, else of the most recent earlier detector run."""
        if k in self.detections:return self.detections[k]
        earlier=[d for d in self.detections if d<=k]
        return self.detections[earlier[-1]] if earlier else []

    def flush(self):
        now=time.monotonic()
        for k in list(self.images):
            msg,arrived=self.images[k]
            if k not in self.lanes and now-arrived<2.0:continue
            if now-arrived<self.wait:continue
            del self.images[k]
            image=cv2.imdecode(np.frombuffer(msg.data,np.uint8),cv2.IMREAD_COLOR)
            if image is None:continue
            draw_overlay(image,self.lanes.pop(k,None),self.latest_boxes(k),self.metric.pop(k,None))
            ok,data=cv2.imencode(".jpg",image,[cv2.IMWRITE_JPEG_QUALITY,85])
            if not ok:continue
            out=CompressedImage();out.header=msg.header;out.format="jpeg";out.data=data.tobytes()
            self.annotated.publish(out)
            if self.save_dir:
                with open(os.path.join(self.save_dir,k+".jpg"),"wb") as f:f.write(out.data)
        for store in (self.lanes,self.metric):
            while len(store)>120:store.pop(next(iter(store)))


def main():
    rclpy.init();node=Visualiser()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()
