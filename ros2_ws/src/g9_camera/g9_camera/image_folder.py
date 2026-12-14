"""Publish a folder of recorded images as the front camera topic.

Lets the perception and visualiser nodes run on loose recordings such as
ATLAS_records (Point Grey Flea3, 964x724) exactly as on a live camera:
  <camera_prefix>/image_raw/compressed   sensor_msgs/CompressedImage

JPEG files are sent unchanged; other formats are encoded to JPEG. With
original_timing the gaps between files follow the nanosecond stamps in their
names, divided by `speed`; otherwise `rate` (Hz) is used. No CameraInfo is
published because these recordings have no calibration.
"""
import os
import time
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time as TimeMsg
from sensor_msgs.msg import CompressedImage
from g9.images import list_images


class ImageFolder(Node):
    def __init__(self):
        super().__init__("g9_image_folder")
        def param(name,default):return self.declare_parameter(name,default).value
        folder=param("folder","/images")
        prefix=param("camera_prefix",os.getenv("CAMERA_NAMESPACE","/sensors/camera_front"))
        self.frame_id=param("frame_id","camera_front_optical_frame")
        self.speed=max(1e-3,float(param("speed",1.0)))
        self.rate=max(1e-3,float(param("rate",1.0)))
        self.timing=bool(param("original_timing",True))
        self.stamps=bool(param("original_stamps",True))
        self.loop=bool(param("loop",False))
        self.items=list_images(folder);self.index=0;self.start=None
        self.pub=self.create_publisher(CompressedImage,prefix+"/image_raw/compressed",qos_profile_sensor_data)
        self.get_logger().info(f"{len(self.items)} imagens em {folder}")
        self.create_timer(.01,self.tick)

    def due(self,i):
        """Seconds after start at which item i is published."""
        first,current=self.items[0][3],self.items[i][3]
        if self.timing and first is not None and current is not None:
            return (current-first)/1e9/self.speed
        return i/self.rate

    def tick(self):
        if self.index>=len(self.items):
            if not self.loop:
                self.get_logger().info("Fim da pasta");raise SystemExit
            self.index=0;self.start=None
        if self.start is None:self.start=time.monotonic()
        if time.monotonic()-self.start<self.due(self.index):return
        path,frame,session,ns=self.items[self.index];self.index+=1
        if path.suffix.lower() in (".jpg",".jpeg"):data=path.read_bytes()
        else:
            image=cv2.imread(str(path))
            if image is None:return
            data=cv2.imencode(".jpg",image)[1].tobytes()
        msg=CompressedImage();msg.format="jpeg";msg.data=data;msg.header.frame_id=self.frame_id
        if self.stamps and ns is not None:msg.header.stamp=TimeMsg(sec=ns//10**9,nanosec=ns%10**9)
        else:msg.header.stamp=self.get_clock().now().to_msg()
        self.pub.publish(msg)


def main():
    rclpy.init();node=ImageFolder()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,SystemExit):pass
    finally:node.destroy_node();rclpy.try_shutdown()
