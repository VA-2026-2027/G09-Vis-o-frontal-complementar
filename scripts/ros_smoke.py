"""Run a real ROS 2 launch and verify live sensor/perception/control traffic.

Execute inside the built image. This uses synthetic sensors, never hardware.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry,Path as LanePath
from sensor_msgs.msg import CompressedImage
from vision_msgs.msg import Detection2DArray


def main():
    parser=argparse.ArgumentParser();parser.add_argument("--scenario",choices=["follow","overtake","blocked"],default="overtake")
    parser.add_argument("--duration",type=float,default=35)
    parser.add_argument("--output",default="/data/ros_smoke.json");args=parser.parse_args()
    mode="follow" if args.scenario=="follow" else "overtake"
    log=Path('/tmp/g9_ros_smoke.log')
    with log.open('w') as stream:
        child=subprocess.Popen(["ros2","launch","g9_camera","simulation.launch.py",f"scenario:={args.scenario}",f"manoeuvre:={mode}"],stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
        rclpy.init();node=Node("g9_smoke_observer")
        counts={"odom":0,"images":0,"detections":0,"metric_paths":0};state={"x":0.,"y":0.,"speed":0.,"max_y":0.}
        def odom(m):
            counts["odom"]+=1;state.update(x=m.pose.pose.position.x,y=m.pose.pose.position.y,speed=m.twist.twist.linear.x)
            state["max_y"]=max(state["max_y"],state["y"])
        def image(m):counts["images"]+=1
        def detection(m):counts["detections"]+=1
        def path(m):counts["metric_paths"]+=int(bool(m.poses))
        node.create_subscription(Odometry,"/odom",odom,qos_profile_sensor_data)
        node.create_subscription(CompressedImage,"/sensors/camera_front/image_raw/compressed",image,qos_profile_sensor_data)
        node.create_subscription(Detection2DArray,"/perception/camera_front/detections",detection,qos_profile_sensor_data)
        node.create_subscription(LanePath,"/perception/camera_front/lane_path",path,qos_profile_sensor_data)
        deadline=time.monotonic()+args.duration
        try:
            while time.monotonic()<deadline and child.poll() is None:rclpy.spin_once(node,timeout_sec=.1)
        finally:
            child.send_signal(signal.SIGINT) if child.poll() is None else None
            try:child.wait(timeout=10)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
            node.destroy_node();rclpy.shutdown()
    passed=(counts['odom']>100 and counts['images']>30 and counts['detections']>3 and counts['metric_paths']>10)
    if args.scenario=='overtake':passed=passed and state['max_y']>3.2 and abs(state['y'])<.25 and state['x']>60
    elif args.scenario=='blocked':passed=passed and state['max_y']<.2 and state['speed']<.2
    else:passed=passed and state['x']>50 and abs(state['y'])<.2
    result=dict(scenario=args.scenario,lane_source="camera perception Path",wall_duration_s=args.duration,counts=counts,final=state,passed=bool(passed))
    out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
    if not passed:print(log.read_text()[-16000:]);raise SystemExit(1)


if __name__=='__main__':main()
