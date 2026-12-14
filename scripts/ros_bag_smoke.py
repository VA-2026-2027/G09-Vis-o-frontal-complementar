"""Synthetic end-to-end preflight, MCAP recording and export smoke test."""
import argparse
import csv
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def stop(process):
    if process is None or process.poll() is not None:return
    process.send_signal(signal.SIGINT)
    try:process.wait(timeout=12)
    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',default='/data/bag_smoke')
    args=parser.parse_args();out=Path(args.output)
    if out.exists():raise SystemExit('Output already exists; choose a new directory')
    simulation=recorder=None
    with open('/tmp/g9_bag_smoke.log','w') as log:
        try:
            simulation=subprocess.Popen(['ros2','launch','g9_camera','simulation.launch.py'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            subprocess.run(['ros2','run','g9_camera','preflight'],check=True,timeout=20)
            recorder=subprocess.Popen(['ros2','bag','record','-s','mcap','-o',str(out),
                '--qos-profile-overrides-path','/opt/g9/config/qos_record.yaml',
                '/sensors/camera_front/image_raw/compressed','/sensors/camera_front/camera_info',
                '/perception/camera_front/detections','/tf','/tf_static'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            time.sleep(6)
            stop(recorder)
            if not (out/'metadata.yaml').exists() or not list(out.glob('*.mcap')):
                raise RuntimeError('MCAP recording not finalised')
            subprocess.run(['ros2','bag','info',str(out)],check=True)
            exported=out.with_name(out.name+'_export')
            subprocess.run(['ros2','run','g9_camera','export_bag',str(out),str(exported),'--every','5'],check=True)
            with (exported/'frames.csv').open() as stream:
                if not list(csv.DictReader(stream)):raise RuntimeError('No eligible frames exported')
            print('MCAP preflight, record and export smoke test passed')
        finally:
            stop(recorder);stop(simulation)


if __name__=='__main__':main()
