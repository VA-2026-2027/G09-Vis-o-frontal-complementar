import os
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from sensor_msgs.msg import CompressedImage,CameraInfo
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray,MultiArrayDimension
from vision_msgs.msg import Detection2DArray,Detection2D,ObjectHypothesisWithPose
from tf2_ros import Buffer,TransformListener,TransformException
from g9.vision import lane_path,lane_markings_image,Detector
from g9.overlay import encode_pixel_lanes


def quaternion_matrix(q):
    x,y,z,w=q.x,q.y,q.z,q.w
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


class Perception(Node):
    def __init__(self):
        super().__init__("g9_perception")
        def param(name,default):return self.declare_parameter(name,default).value
        self.prefix=param("camera_prefix",os.getenv("CAMERA_NAMESPACE","/sensors/camera_front"))
        self.base=param("base_frame","base_link")
        self.every=max(1,int(param("detection_every_n",5)))
        self.detector=Detector(param("model",os.getenv("YOLO_MODEL","")))
        self.info=None; self.count=0
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.create_subscription(CameraInfo,self.prefix+"/camera_info",self.camera_info,qos_profile_sensor_data)
        self.create_subscription(CompressedImage,self.prefix+"/image_raw/compressed",self.image,qos_profile_sensor_data)
        self.path_pub=self.create_publisher(Path,"/perception/camera_front/lane_path",10)
        self.det_pub=self.create_publisher(Detection2DArray,"/perception/camera_front/detections",10)
        # Pixel-space lanes need no calibration; metric lane_path does.
        # Drawing is done by the separate visualiser node.
        self.pixel_pub=self.create_publisher(Float32MultiArray,"/perception/camera_front/lane_pixels",10)

    def camera_info(self,msg):self.info=msg

    def image(self,msg):
        image=cv2.imdecode(np.frombuffer(msg.data,dtype=np.uint8),cv2.IMREAD_COLOR)
        if image is None:return
        source_image=image
        h,w=image.shape[:2]
        k=r=origin=None
        if (self.info and self.info.k[0]>0 and self.info.width==w and self.info.height==h
                and self.info.header.frame_id==msg.header.frame_id):
            k=np.array(self.info.k).reshape(3,3)
            distortion=np.array(self.info.d)
            if self.info.distortion_model in ("plumb_bob","rational_polynomial"):
                image=cv2.undistort(image,k,distortion)
            elif np.any(distortion):
                k=None # Unsupported camera model must not yield metric paths.
            try:
                transform=self.buffer.lookup_transform(self.base,msg.header.frame_id,
                                                       Time.from_msg(msg.header.stamp),timeout=Duration(seconds=.03))
                r=quaternion_matrix(transform.transform.rotation)
                p=transform.transform.translation;origin=np.array([p.x,p.y,p.z])
            except TransformException:pass
        points,score=lane_path(image,k,r,origin)
        path=Path();path.header.stamp=msg.header.stamp;path.header.frame_id=self.base
        for x,y in points:
            p=PoseStamped();p.header=path.header;p.pose.position.x=float(x);p.pose.position.y=float(y);p.pose.orientation.w=1.0
            path.poses.append(p)
        # Empty path is explicit invalid evidence; no stale path is repeated.
        self.path_pub.publish(path)
        # Detections remain in the original image coordinates so exported raw
        # frames and annotation boxes share the same pixel geometry.
        # Float32MultiArray has no header: the image stamp travels in the
        # dimension label (sec_nsec) so the visualiser can pair it with the frame.
        lanes=Float32MultiArray();lanes.data=encode_pixel_lanes(lane_markings_image(source_image))
        lanes.layout.dim=[MultiArrayDimension(label=f"{msg.header.stamp.sec}_{msg.header.stamp.nanosec:09d}",size=9,stride=9)]
        self.pixel_pub.publish(lanes)
        image=source_image
        self.count+=1
        if (self.count-1)%self.every==0:
            detections=Detection2DArray();detections.header=msg.header
            try:boxes=self.detector.detect(image)
            except (cv2.error,ValueError) as error:
                self.get_logger().error(str(error));boxes=[]
            for x,y,bw,bh,label,confidence in boxes:
                d=Detection2D();d.header=msg.header
                d.bbox.center.position.x=float(x+bw/2);d.bbox.center.position.y=float(y+bh/2)
                d.bbox.size_x=float(bw);d.bbox.size_y=float(bh)
                hypothesis=ObjectHypothesisWithPose();hypothesis.hypothesis.class_id=label
                # HOG confidence is a logistic mapping of its SVM margin,
                # bounded to [0,1] but not a calibrated probability.
                hypothesis.hypothesis.score=float(confidence)
                d.results.append(hypothesis);detections.detections.append(d)
            self.det_pub.publish(detections)


def main():
    rclpy.init();node=Perception()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()
