"""ROS 2 view of the deterministic simulator; no Gazebo dependency.

Virtual lane geometry is published separately from RGB perception for isolated
controller experiments. The default ROS launch uses the camera perception Path.
"""
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist,PoseStamped,TransformStamped
from nav_msgs.msg import Odometry,Path
from sensor_msgs.msg import LaserScan,CameraInfo,CompressedImage
from visualization_msgs.msg import Marker,MarkerArray
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from g9.control import Pose,Command,bicycle_step
from g9.simulation import scenario_objects,laser_scan
from g9.camera_simulation import render_camera


class Simulator(Node):
    def __init__(self):
        super().__init__("g9_simulator")
        self.scenario=self.declare_parameter("scenario","follow").value
        self.pose=Pose();self.t=0.0;self.command=Twist();self.command_time=-1e9
        self.create_subscription(Twist,"/simulation/cmd_vel",self.command_cb,10)
        self.odom_pub=self.create_publisher(Odometry,"/odom",10)
        self.scan_pub=self.create_publisher(LaserScan,"/scan",10)
        self.lane_pub=self.create_publisher(Path,"/simulation/lane_path",10)
        self.image_pub=self.create_publisher(CompressedImage,"/sensors/camera_front/image_raw/compressed",10)
        self.info_pub=self.create_publisher(CameraInfo,"/sensors/camera_front/camera_info",10)
        self.marker_pub=self.create_publisher(MarkerArray,"/simulation/markers",10)
        self.tf=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
        tr=TransformStamped();tr.header.stamp=self.get_clock().now().to_msg()
        tr.header.frame_id="base_link";tr.child_frame_id="camera_front_optical_frame"
        tr.transform.translation.z=1.2
        q=tr.transform.rotation;q.x=-.5;q.y=.5;q.z=-.5;q.w=.5
        self.static.sendTransform(tr)
        self.create_timer(.05,self.tick)

    def command_cb(self,msg):
        self.command=msg;self.command_time=self.get_clock().now().nanoseconds/1e9

    def tick(self):
        now=self.get_clock().now();stamp=now.to_msg();pose=self.pose
        objects=scenario_objects(self.scenario,self.t)
        odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id="odom";odom.child_frame_id="base_link"
        odom.pose.pose.position.x=pose.x;odom.pose.pose.position.y=pose.y
        odom.pose.pose.orientation.z=math.sin(pose.yaw/2);odom.pose.pose.orientation.w=math.cos(pose.yaw/2)
        odom.twist.twist.linear.x=pose.speed;self.odom_pub.publish(odom)
        transform=TransformStamped();transform.header=odom.header;transform.child_frame_id="base_link"
        transform.transform.translation.x=pose.x;transform.transform.translation.y=pose.y
        transform.transform.rotation=odom.pose.pose.orientation;self.tf.sendTransform(transform)
        scan=LaserScan();scan.header=odom.header;scan.header.frame_id="base_link"
        scan.angle_min=-math.pi;scan.angle_increment=2*math.pi/360;scan.angle_max=math.pi-scan.angle_increment
        scan.range_min=.05;scan.range_max=80.;scan.scan_time=.05
        scan.ranges=laser_scan(pose,objects);self.scan_pub.publish(scan)
        lane=Path();lane.header=scan.header
        c,s=math.cos(pose.yaw),math.sin(pose.yaw)
        for dx in range(3,20):
            point=PoseStamped();point.header=lane.header
            point.pose.position.x=c*dx-s*pose.y;point.pose.position.y=-s*dx-c*pose.y;point.pose.orientation.w=1.
            lane.poses.append(point)
        self.lane_pub.publish(lane)
        # Synthetic pinhole RGB image. No distortion, shadows or real textures.
        if round(self.t/.05)%2==0:self.camera(stamp)
        markers=MarkerArray()
        for i,v in enumerate(objects+[]):
            m=Marker();m.header=odom.header;m.ns="vehicles";m.id=i;m.type=Marker.CUBE;m.action=Marker.ADD
            m.pose.position.x=float(v.x);m.pose.position.y=float(v.y);m.pose.position.z=.7;m.pose.orientation.w=1.
            m.scale.x=v.length;m.scale.y=v.width;m.scale.z=1.4;m.color.r=.8;m.color.g=.3;m.color.a=1.
            markers.markers.append(m)
        self.marker_pub.publish(markers)
        fresh=now.nanoseconds/1e9-self.command_time<.5
        speed=self.command.linear.x if fresh else 0.
        steer=math.atan(2.6*self.command.angular.z/max(.2,speed)) if fresh else 0.
        self.pose=bicycle_step(pose,Command(speed,steer,"ROS"),.05);self.t+=.05

    def camera(self,stamp):
        image=render_camera(self.pose)
        info=CameraInfo();info.header.stamp=stamp;info.header.frame_id="camera_front_optical_frame"
        info.width=640;info.height=480;info.distortion_model="plumb_bob";info.d=[0.]*5
        info.k=[500.,0.,320.,0.,500.,240.,0.,0.,1.];info.r=[1.,0.,0.,0.,1.,0.,0.,0.,1.]
        info.p=[500.,0.,320.,0.,0.,500.,240.,0.,0.,0.,1.,0.];self.info_pub.publish(info)
        ok,data=cv2.imencode(".jpg",image)
        if ok:
            msg=CompressedImage();msg.header=info.header;msg.format="jpeg";msg.data=data.tobytes();self.image_pub.publish(msg)


def main():
    rclpy.init();node=Simulator()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()
