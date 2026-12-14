"""Reject acquisition without images, measured calibration and a TF chain."""
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage,CameraInfo
from tf2_ros import Buffer,TransformListener


def main():
    rclpy.init();node=Node("g9_preflight")
    prefix=os.getenv("CAMERA_NAMESPACE","/sensors/camera_front")
    info=[];images=[];buffer=Buffer();listener=TransformListener(buffer,node)
    node.create_subscription(CameraInfo,prefix+"/camera_info",lambda m:info.append(m),qos_profile_sensor_data)
    node.create_subscription(CompressedImage,prefix+"/image_raw/compressed",lambda m:images.append(m),qos_profile_sensor_data)
    deadline=time.monotonic()+12
    valid=False
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.1)
        if info and len(images)>=5:
            m=info[-1];image=images[-1]
            valid=(m.k[0]>0 and m.k[4]>0 and m.width>0 and m.height>0
                   and m.header.frame_id==image.header.frame_id and len(image.data)>100
                   and buffer.can_transform("base_link",image.header.frame_id,Time.from_msg(image.header.stamp)))
            if valid:break
    node.destroy_node();rclpy.shutdown()
    if not valid:raise SystemExit("Acquisition refused: missing images, calibration or base_link TF")
    print("Preflight OK: compressed images, CameraInfo and TF available")
