"""Deterministic 2D bicycle simulator with rectangle ray-cast LaserScan.

Ground truth is used by sensors and evaluation only. The controller gets a
scan-derived observation, odometry and a virtual lane observation. The latter
is an explicit abstraction: these runs do not validate RGB perception.
"""
import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
from .control import Pose, Controller, Observation, bicycle_step, clip


@dataclass
class Vehicle:
    x: float
    y: float
    speed: float = 0.0
    length: float = 4.2
    width: float = 1.8
    yaw: float = 0.0


def ray_rectangle(ox, oy, dx, dy, vehicle):
    c, s = math.cos(vehicle.yaw), math.sin(vehicle.yaw)
    px, py = ox - vehicle.x, oy - vehicle.y
    origin = (c * px + s * py, -s * px + c * py)
    direction = (c * dx + s * dy, -s * dx + c * dy)
    near, far = 0.0, math.inf
    for p, d, half in zip(origin, direction, (vehicle.length / 2, vehicle.width / 2)):
        if abs(d) < 1e-9:
            if abs(p) > half:
                return math.inf
        else:
            a, b = (-half - p) / d, (half - p) / d
            near, far = max(near, min(a, b)), min(far, max(a, b))
            if near > far:
                return math.inf
    return near


def laser_scan(pose, vehicles, count=360, maximum=80.0):
    result = []
    for i in range(count):
        angle = pose.yaw - math.pi + i * 2 * math.pi / count
        value = min([maximum] + [ray_rectangle(pose.x, pose.y, math.cos(angle), math.sin(angle), v)
                                  for v in vehicles])
        result.append(value if value < maximum else math.inf)
    return result


def scan_points(scan, angle_min=-math.pi, increment=None):
    increment = increment if increment is not None else 2 * math.pi / len(scan)
    return [(r * math.cos(angle_min + i * increment), r * math.sin(angle_min + i * increment))
            for i, r in enumerate(scan) if math.isfinite(r) and 0.05 < r <= 80]


class Observer:
    """Estimate front gap/lead speed from scan and reserve a lane corridor."""
    def __init__(self):
        self.previous_gap = None
        self.filtered_speed = 0.0

    def observe(self, pose, points, dt, lane_y=0.0, lane_valid=True, fresh=True):
        # Rotate scan points into road-aligned offsets. This straight-road
        # demonstration uses odom axes aligned with the road.
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        world = [(c * x - s * y, s * x + c * y + pose.y) for x, y in points]
        front = [x - 2.1 for x, y in world if x > 2.1 and abs(y - pose.y) < 1.1]
        gap = max(0.0, min(front)) if front else math.inf
        if math.isfinite(gap) and self.previous_gap is not None:
            # Ignore abrupt target switches; reset after loss of target.
            derivative = (gap - self.previous_gap) / dt
            if abs(derivative) < 20:
                estimate = clip(derivative + pose.speed, 0, 15)
                self.filtered_speed = 0.7 * self.filtered_speed + 0.3 * estimate
        else:
            self.filtered_speed = 0.0
        self.previous_gap = gap if math.isfinite(gap) else None
        # Expanded corridors: no object surface may be inside this envelope.
        # The wide rear window catches fast traffic in the blocked test.
        left_clear = not any(-40 < x < 50 and lane_y + 2.2 < y < lane_y + 4.8 for x, y in world)
        return_clear = not any(-8 < x < 14 and lane_y - 1.3 < y < lane_y + 1.3 for x, y in world)
        return Observation(gap, self.filtered_speed, left_clear, return_clear,
                           lane_valid, lane_y, fresh)


def corners(v):
    c, s = math.cos(v.yaw), math.sin(v.yaw)
    return [(v.x + c*x - s*y, v.y + s*x + c*y)
            for x, y in ((-v.length/2,-v.width/2),(-v.length/2,v.width/2),
                         (v.length/2,v.width/2),(v.length/2,-v.width/2))]


def overlaps(a, b):
    ca, cb = corners(a), corners(b)
    for polygon in (ca, cb):
        for i in range(2):
            p, q = polygon[i], polygon[i+1]
            axis = (-(q[1]-p[1]), q[0]-p[0])
            va = [x*axis[0] + y*axis[1] for x,y in ca]
            vb = [x*axis[0] + y*axis[1] for x,y in cb]
            if max(va) < min(vb) or max(vb) < min(va):
                return False
    return True


def scenario_objects(name, t):
    if name == "follow":
        # Lead brakes after 12 s, then resumes after 20 s.
        if t < 12: return [Vehicle(30 + 3*t, 0, 3)]
        if t < 14: return [Vehicle(66 + 3*(t-12) - 0.5*(t-12)**2, 0, 3-(t-12))]
        if t < 20: return [Vehicle(70 + (t-14), 0, 1)]
        return [Vehicle(76 + 2.5*(t-20), 0, 2.5)]
    if name == "blocked":
        return [Vehicle(38,0), Vehicle(36,3.5)]
    return [Vehicle(38,0)]


def run(name="follow", duration=40.0, dt=0.05):
    if name not in ("follow", "overtake", "blocked", "dropout"):
        raise ValueError("unknown scenario")
    controller = Controller("follow" if name == "follow" else "overtake")
    observer, pose, rows, collisions = Observer(), Pose(), [], 0
    min_gap = math.inf
    states = []
    for k in range(round(duration/dt)):
        t = k * dt
        vehicles = scenario_objects(name, t)
        scan = laser_scan(pose, vehicles)
        obs = observer.observe(pose, scan_points(scan), dt, fresh=not (name == "dropout" and t > 8))
        cmd = controller.step(pose, obs, dt)
        ego = Vehicle(pose.x,pose.y,pose.speed,yaw=pose.yaw)
        collided = any(overlaps(ego,v) for v in vehicles)
        collisions += int(collided)
        # Evaluation uses ground truth, independently of sensor availability.
        for v in vehicles:
            if abs(pose.y-v.y) < 1.8 and v.x > pose.x:
                min_gap = min(min_gap, v.x - pose.x - 4.2)
        if cmd.state not in states: states.append(cmd.state)
        rows.append(dict(t=round(t,3), x=pose.x, y=pose.y, yaw=pose.yaw,
                         speed=pose.speed, commanded_speed=cmd.speed,
                         gap=obs.gap if math.isfinite(obs.gap) else "",
                         state=cmd.state, collision=int(collided)))
        pose = bicycle_step(pose,cmd,dt)
    result = dict(scenario=name,duration_s=duration,dt_s=dt,
                  collisions=collisions,min_same_lane_gap_m=min_gap,
                  final_x_m=pose.x,final_y_m=pose.y,final_speed_mps=pose.speed,
                  states=states,source="deterministic synthetic simulation")
    return rows,result


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--scenario",choices=["follow","overtake","blocked","dropout","all"],default="all")
    p.add_argument("--output",default="results")
    args=p.parse_args()
    out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
    summaries=[]
    for name in (["follow","overtake","blocked","dropout"] if args.scenario=="all" else [args.scenario]):
        rows,summary=run(name)
        with (out/f"{name}.csv").open("w",newline="",encoding="utf-8") as f:
            writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
        summaries.append(summary)
    (out/"summary.json").write_text(json.dumps(summaries,indent=2,allow_nan=False),encoding="utf-8")
    print(json.dumps(summaries,indent=2))


if __name__ == "__main__": main()
