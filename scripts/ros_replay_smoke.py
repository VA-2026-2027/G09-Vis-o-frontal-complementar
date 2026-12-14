"""Verify that the perception node reprocesses an existing MCAP with /clock."""
import argparse,json,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path as LanePath


def stop(p):
    if p is None or p.poll() is not None:return
    p.send_signal(signal.SIGINT)
    try:p.wait(timeout=10)
    except subprocess.TimeoutExpired:p.kill();p.wait()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('bag');parser.add_argument('--output',default='/data/replay_smoke.json');args=parser.parse_args()
    rclpy.init();node=Node('g9_replay_observer');counts={'paths':0,'valid_paths':0}
    def callback(msg):counts['paths']+=1;counts['valid_paths']+=int(bool(msg.poses))
    node.create_subscription(LanePath,'/perception/camera_front/lane_path',callback,10)
    playback=None
    with open('/tmp/g9_replay_smoke.log','w') as log:
        perception=subprocess.Popen(['ros2','run','g9_camera','perception','--ros-args','-p','use_sim_time:=true'],stdout=log,stderr=subprocess.STDOUT)
        try:
            end=time.monotonic()+1.5
            while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
            playback=subprocess.Popen(['ros2','bag','play',args.bag,'--clock','--topics',
                '/sensors/camera_front/image_raw/compressed','/sensors/camera_front/camera_info','/tf','/tf_static'],stdout=log,stderr=subprocess.STDOUT)
            end=time.monotonic()+15
            while playback.poll() is None and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
            result=dict(source='synthetic MCAP replay',counts=counts,passed=counts['valid_paths']>5 and playback.poll()==0)
            out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
            if not result['passed']:raise RuntimeError('MCAP replay did not yield sufficient valid paths')
        finally:stop(playback);stop(perception);node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
