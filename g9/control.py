"""Pure Python controller, shared by deterministic and ROS 2 simulation.

Inputs are observations, never simulator ground truth. SI units, x forward,
y left; two straight lanes. This is an educational simulator controller.
"""
from dataclasses import dataclass
import math


def clip(x, lo, hi):
    return max(lo, min(hi, x))


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    speed: float = 0.0


@dataclass
class Observation:
    gap: float = math.inf  # front bumper to object, metres
    lead_speed: float = 0.0
    left_clear: bool = False
    return_clear: bool = False
    lane_valid: bool = True
    lane_y: float = 0.0  # centre of original lane in odom frame
    fresh: bool = True


@dataclass
class Command:
    speed: float
    steering: float
    state: str


class Controller:
    def __init__(self, manoeuvre="follow", cruise=6.0, lane_width=3.5):
        if manoeuvre not in ("follow", "overtake"):
            raise ValueError("manoeuvre must be follow or overtake")
        self.manoeuvre = manoeuvre
        self.cruise = cruise
        self.lane_width = lane_width
        self.state = "FOLLOW"
        self.stationary_time = 0.0
        self.obstacle_end = None
        self.last_speed = 0.0

    def step(self, pose, obs, dt):
        if not (0 < dt <= 0.5):
            raise ValueError("dt outside (0, 0.5]")
        if not obs.fresh or not obs.lane_valid:
            self.last_speed = 0.0
            return Command(0.0, 0.0, "STOP_INVALID_INPUT")
        if math.isnan(obs.gap) or obs.gap < 0:
            self.last_speed = 0.0
            return Command(0.0, 0.0, "STOP_INVALID_RANGE")
        # Constant-time-headway ACC. Speed command and simulated actuator are
        # both limited; hard stop at 2 m is an extra guard, not collision proof.
        desired_gap = 5.0 + 1.4 * pose.speed
        target = self.cruise
        if math.isfinite(obs.gap):
            target = clip(obs.lead_speed + 0.6 * (obs.gap - desired_gap), 0, self.cruise)
        if obs.gap < 2.0:
            target = 0.0
        self.stationary_time = (self.stationary_time + dt
                                if obs.lead_speed < 0.3 and obs.gap < 38 else 0.0)
        if (self.manoeuvre == "overtake" and self.state == "FOLLOW"
                and self.stationary_time >= 1.5 and 10 < obs.gap < 32
                and obs.left_clear):
            self.state = "CHANGE_LEFT"
            # scan measures the near face; add ego half-length and obstacle
            # length plus clearance. Obstacle length is a configured prior.
            self.obstacle_end = pose.x + 2.1 + obs.gap + 4.2 + 6.0
        if self.state in ("CHANGE_LEFT", "PASS") and not obs.left_clear:
            self.last_speed = 0.0
            return Command(0.0, 0.0, "STOP_LEFT_OCCUPIED")
        if self.state == "CHANGE_LEFT" and abs(pose.y - obs.lane_y - self.lane_width) < 0.16 and abs(pose.yaw) < 0.08:
            self.state = "PASS"
        if self.state == "PASS" and pose.x > self.obstacle_end and obs.return_clear:
            self.state = "RETURN"
        if self.state == "RETURN" and not obs.return_clear:
            self.last_speed = 0.0
            return Command(0.0, 0.0, "STOP_RETURN_OCCUPIED")
        if self.state == "RETURN" and abs(pose.y - obs.lane_y) < 0.16 and abs(pose.yaw) < 0.08:
            self.state = "COMPLETE"
        target_y = obs.lane_y + (self.lane_width if self.state in ("CHANGE_LEFT", "PASS") else 0.0)
        if self.state in ("CHANGE_LEFT", "PASS", "RETURN"):
            target = min(self.cruise, 3.0)
            # While leaving the original lane, still respect frontal stopping
            # distance. Side/return occupancy guards cover adjacent traffic.
            if self.state == "CHANGE_LEFT" and abs(pose.y - obs.lane_y) < 1.8:
                target = min(target, max(0.0, 0.6 * (obs.gap - 5.0)))
        # Look-ahead lateral feedback for the bicycle model.
        # Gradual lane changes retain useful road markings inside a narrow
        # forward camera view and avoid large heading excursions at low speed.
        desired_heading = clip(math.atan2(0.65 * (target_y - pose.y), max(2.0, pose.speed)), -.18, .18)
        steering = clip(1.15 * (desired_heading - pose.yaw), -0.40, 0.40)
        target = clip(target, max(0.0, self.last_speed - 3.5 * dt), self.last_speed + 1.5 * dt)
        self.last_speed = target
        return Command(target, steering, self.state)


def bicycle_step(pose, cmd, dt, wheelbase=2.6):
    acceleration = clip((cmd.speed - pose.speed) / dt, -4.5, 2.0)
    speed = max(0.0, pose.speed + acceleration * dt)
    v_mid = (pose.speed + speed) * 0.5
    yaw_rate = v_mid / wheelbase * math.tan(clip(cmd.steering, -0.45, 0.45))
    mid = pose.yaw + 0.5 * yaw_rate * dt
    return Pose(pose.x + v_mid * math.cos(mid) * dt,
                pose.y + v_mid * math.sin(mid) * dt,
                pose.yaw + yaw_rate * dt, speed)
