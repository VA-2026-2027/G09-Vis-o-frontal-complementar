"""Image-based integration regression using ideal pinhole road markings."""
import argparse
import json
import math
from pathlib import Path
from .control import Controller,Pose,bicycle_step
from .simulation import Observer,Vehicle,scenario_objects,laser_scan,scan_points,overlaps


def render_camera(pose):
    import cv2
    import numpy as np
    image=np.full((480,640,3),65,dtype=np.uint8);image[:240]=(150,100,60)
    c,s=math.cos(pose.yaw),math.sin(pose.yaw)
    for lateral in (-1.75,1.75,5.25):
        pixels=[]
        for distance in np.linspace(2,40,180):
            dx,dy=distance,lateral-pose.y
            x,y=c*dx+s*dy,-s*dx+c*dy
            if x>.5:pixels.append((round(320-500*y/x),round(240+600/x)))
        if len(pixels)>1:cv2.polylines(image,[np.array(pixels,np.int32)],False,(255,255,255),5)
    return image


def run(duration=40.0):
    import numpy as np
    from .vision import lane_path
    controller=Controller('overtake');observer=Observer();pose=Pose();path=[];saved_lane=0.
    k=np.array([[500.,0,320],[0,500,240],[0,0,1]])
    r=np.array([[0,0,1],[-1,0,0],[0,-1,0]],dtype=float)
    states=[];collisions=0;frames=valid_frames=0;max_y=0.
    for step in range(round(duration/.05)):
        t=step*.05;objects=scenario_objects('overtake',t)
        if step%2==0:
            path,_=lane_path(render_camera(pose),k,r,np.array([0,0,1.2]))
            frames+=1;valid_frames+=int(bool(path))
        if controller.state=='FOLLOW' and path:
            x,y=min(path,key=lambda p:abs(p[0]-5))
            saved_lane=pose.y+math.sin(pose.yaw)*x+math.cos(pose.yaw)*y
        obs=observer.observe(pose,scan_points(laser_scan(pose,objects)),.05,
                             lane_y=saved_lane,lane_valid=bool(path))
        command=controller.step(pose,obs,.05)
        if command.state not in states:states.append(command.state)
        ego=Vehicle(pose.x,pose.y,pose.speed,yaw=pose.yaw)
        collisions+=int(any(overlaps(ego,v) for v in objects))
        max_y=max(max_y,pose.y);pose=bicycle_step(pose,command,.05)
    return dict(source='synthetic RGB lane perception plus ray-cast LiDAR',duration_s=duration,
                frames=frames,valid_lane_frames=valid_frames,collisions=collisions,states=states,
                final_x_m=pose.x,final_y_m=pose.y,max_y_m=max_y)


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',default='results/camera_overtake.json');args=p.parse_args()
    result=run();out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(result,indent=2),encoding='utf-8');print(json.dumps(result,indent=2))


if __name__=='__main__':main()
