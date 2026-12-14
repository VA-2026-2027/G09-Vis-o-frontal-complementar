"""Simulation-only ROS adapter. Inputs must use the documented aligned frames."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry,Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from g9.control import Controller,Pose
from g9.simulation import Observer,scan_points


class Behaviour(Node):
    def __init__(self):
        super().__init__("g9_behaviour")
        mode=self.declare_parameter("manoeuvre","follow").value
        self.controller=Controller(mode);self.observer=Observer()
        self.odom=self.scan=self.lane=None
        self.pub=self.create_publisher(Twist,"/simulation/cmd_vel",10)
        for kind,topic,attr in [(Odometry,"/odom","odom"),(LaserScan,"/scan","scan"),(Path,"/perception/camera_front/lane_path","lane")]:
            self.create_subscription(kind,topic,lambda m,a=attr:setattr(self,a,m),qos_profile_sensor_data)
        self.create_timer(.05,self.tick)

    def tick(self):
        command=Twist()
        now=self.get_clock().now().nanoseconds/1e9
        if self.odom is None or self.scan is None or self.lane is None:
            self.pub.publish(command);return
        messages=[self.odom,self.scan,self.lane]
        age=[now-(m.header.stamp.sec+m.header.stamp.nanosec/1e9) for m in messages]
        fresh=all(-.05<=a<.5 for a in age)
        if self.scan.header.frame_id!="base_link" or self.lane.header.frame_id!="base_link" or self.odom.header.frame_id!="odom":
            self.pub.publish(command);return
        q=self.odom.pose.pose.orientation;p=self.odom.pose.pose.position
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        pose=Pose(p.x,p.y,yaw,self.odom.twist.twist.linear.x)
        # A straight road aligned with odom is a scenario requirement. After
        # the lane change starts, retain the original lane reference.
        lane_y=0.0
        if self.lane.poses and self.controller.state=="FOLLOW":
            point=min(self.lane.poses,key=lambda v:abs(v.pose.position.x-5)).pose.position
            lane_y=pose.y+math.sin(yaw)*point.x+math.cos(yaw)*point.y
            self.saved_lane_y=lane_y
        else:lane_y=getattr(self,"saved_lane_y",0.0)
        points=scan_points(self.scan.ranges,self.scan.angle_min,self.scan.angle_increment)
        obs=self.observer.observe(pose,points,.05,lane_y=lane_y,lane_valid=bool(self.lane.poses),fresh=fresh)
        cmd=self.controller.step(pose,obs,.05)
        command.linear.x=cmd.speed
        command.angular.z=cmd.speed/2.6*math.tan(cmd.steering)
        self.pub.publish(command)


def main():
    rclpy.init();node=Behaviour()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():node.pub.publish(Twist())
        node.destroy_node();rclpy.try_shutdown()
