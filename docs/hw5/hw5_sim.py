"""Simulated rover for testing the HW5 coverage controller without the hardware.

It provides the robot interface of coverage.Controller (the same one
coverage_navigator.py provides on the rover). The motion primitives copy the
rover's: turn in place, stop, look for LOOK_TIME, drive with the HW4 heading
controller. The real pose differs from the commanded one through a speed scale
error, a curvature bias and gyro noise. The EKF is robot_control.ekf.PoseEkf with
the rover's noise settings, fed with simulated AprilTag sightings.

Logs use the rover's column names, plus the true pose (tx, ty, ttheta).
"""

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "robot_control"))

from robot_control.coverage import CAMERA_YAW, STEER_KP, pursuit_heading, steer, turn_steps, wrap_angle  # noqa: E402
from robot_control.ekf import GATE, PoseEkf, rank_matches  # noqa: E402

DT = 0.05
DRIVE_SPEED = 0.31           # m/s, as on the rover
TURN_RATE = 2.0              # rad/s in-place turn
STEER_GAIN = 0.86            # rad/s per unit of heading correction (2 x 0.43 on the rover)
MAX_CORRECTION = 0.1
HOLD_HEADING_WITHIN = 0.3
SETTLE_TIME, LOOK_TIME = 0.3, 1.5
MOTION_BLANK = 0.5           # s after a turn or stop before sightings count
FRAME_PERIOD = 0.2           # s, 5 fps detector
SIGHTING_PERIOD = 0.5        # s, per landmark
CAMERA_HALF_FOV = math.radians(50.0)
MAX_RANGE, MIN_RANGE = 2.8, 0.2
MAX_INCIDENCE = math.radians(65.0)  # tags seen more obliquely than this are missed
P_DETECT = 0.85
TAG_SIGMA_RANGE, TAG_SIGMA_MIN = 0.03, 0.02
TAG_SIGMA_BEARING = math.radians(1.5)
SIGMA_RANGE_MOVING = 0.08
# HW2 objects through YOLO: noisier, calibrated to 2 m, and read short beyond that (HW4:
# the water bottle read about 16 cm short at 2.9 m). Some frames show a false positive.
OBJ_SIGMA_RANGE, OBJ_SIGMA_BEARING = 0.05, math.radians(2.0)
OBJ_MAX_RANGE = 3.0
OBJ_SHORT_PER_M = 0.18        # m short per m beyond 2 m
P_FALSE_OBJECT = 0.01         # per frame and object class: a detection somewhere in view


def wall_normal(lm, size):
    """Inward normal of the wall a landmark sits on."""
    x, y = lm["position"]
    wall = lm.get("wall") or min(
        (("left", x), ("right", size[0] - x), ("bottom", y), ("top", size[1] - y)), key=lambda w: w[1])[0]
    return {"left": (1, 0), "right": (-1, 0), "bottom": (0, 1), "top": (0, -1)}[wall]


class SimRobot:
    def __init__(self, cfg, stem, seed=0, noise=1.0, dropout=()):
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        n = noise
        sx, sy, sth = cfg.start
        self.truth = np.array([sx + self.rng.normal(0, 0.01 * n), sy + self.rng.normal(0, 0.01 * n),
                               sth + self.rng.normal(0, math.radians(1.0) * n)])
        self.ekf = PoseEkf(sx, sy, sth)
        self.speed_scale = 1.0 + self.rng.normal(0, 0.04 * n)
        self.curve_bias = self.rng.normal(0, 0.03 * n)    # rad/s while driving
        self.gyro_bias = self.rng.normal(0, 0.003 * n)    # rad/s left after calibration
        self.noise = n
        self.dropout = dropout  # [(t0, t1)] with the camera blind
        self.t = 0.0
        self.v = self.w = 0.0
        self.steer_i = 0.0
        self.last_turn = self.last_drive = -10.0
        self.next_frame = 0.0
        self.last_sighting = {}
        self.used = self.rejected = 0
        self.streak = self.max_streak = 0  # rejections in a row; the rover aborts at 3
        self.layer_name = lambda: ""
        self.on_pose = lambda x, y, sigma: None
        self.normals = {k: wall_normal(lm, cfg.size) for k, lm in cfg.landmarks.items()}
        self.instances = {}
        for name, lm in cfg.ekf_landmarks.items():
            self.instances.setdefault(lm["class"], []).append(name)
        self.log = open(stem + "_pose.csv", "w")
        self.log.write("t,x,y,theta,sx,sy,stheta,used,rejected,rate,left,right,layer,tx,ty,ttheta\n")
        self.obs = open(stem + "_obs.csv", "w")
        self.obs.write("t,name,range,bearing,expected_range,expected_bearing,used\n")
        self.next_log = 0.0

    # ---- robot interface ----
    def pose(self):
        return tuple(float(v) for v in self.ekf.state)

    def sigma(self):
        return math.sqrt(self.ekf.P[0, 0] + self.ekf.P[1, 1])

    def elapsed(self):
        return self.t

    def stopping_distance(self):
        return DRIVE_SPEED * 0.4

    def turn_to(self, target):
        steps = turn_steps(float(self.ekf.state[2]), target)
        for heading in steps[:-1]:
            self.turn_to(heading)
        target = steps[-1]
        if abs(wrap_angle(target - self.ekf.state[2])) < math.radians(5.0):
            return
        s = 1.0 if wrap_angle(target - self.ekf.state[2]) > 0 else -1.0
        end = self.t + 5.0
        while self.t < end and s * wrap_angle(target - self.ekf.state[2]) > math.radians(2.0):
            self.step(0.0, s * TURN_RATE)
        # coasting after the stop, seen by the gyro
        self.step(0.0, s * self.rng.normal(0.0, math.radians(3.0) * self.noise) / DT)
        self.wait(SETTLE_TIME)
        self.look()

    def drive_to(self, gx, gy, guard=lambda: False, origin=None):
        sx, sy = self.ekf.state[:2]
        origin = (float(sx), float(sy)) if origin is None else origin
        leg = math.hypot(gx - sx, gy - sy)
        if leg < 1e-3:
            return "arrived"
        hold, _ = pursuit_heading(sx, sy, origin, (gx, gy))
        end = self.t + 2.5 * leg / DRIVE_SPEED + 1.0
        result = "short"
        while self.t < end:
            if guard():
                result = "preempted"
                break
            x, y = self.ekf.state[:2]
            heading, to_go = pursuit_heading(x, y, origin, (gx, gy))
            if to_go <= 0.0:  # passed the goal along the line
                result = "arrived"
                break
            if math.hypot(gx - x, gy - y) > HOLD_HEADING_WITHIN:
                hold = heading
            err = wrap_angle(hold - self.ekf.state[2])
            corr, self.steer_i = steer(err, self.steer_i, DT, STEER_KP, MAX_CORRECTION)
            self.step(DRIVE_SPEED, STEER_GAIN * corr)
        self.wait(SETTLE_TIME)
        return result

    def look(self):
        self.wait(LOOK_TIME)

    # ---- simulation ----
    def wait(self, duration):
        end = self.t + duration
        while self.t < end - 1e-9:
            self.step(0.0, 0.0)

    def step(self, v, w):
        n = self.noise
        driving = v > 0.0
        turning = abs(w) > math.radians(15.0)
        v_true = v * self.speed_scale * (1.0 + self.rng.normal(0, 0.02 * n))
        w_true = w + (self.curve_bias if driving else 0.0) + (self.rng.normal(0, 0.02 * n) if v or w else 0.0)
        th = self.truth[2] + 0.5 * w_true * DT
        self.truth += (v_true * DT * math.cos(th), v_true * DT * math.sin(th), w_true * DT)
        self.truth[2] = wrap_angle(self.truth[2])
        gyro = w_true + self.gyro_bias + self.rng.normal(0, 0.005)
        if not driving and not turning and abs(gyro) < math.radians(5.0):
            gyro = 0.0  # the rover zeroes slow rates when stopped
        self.ekf.predict(v, gyro, DT)
        self.t += DT
        if turning:
            self.last_turn = self.t
        if driving:
            self.last_drive = self.t
        self.v, self.w = v, w
        if self.t >= self.next_frame:
            self.next_frame = self.t + FRAME_PERIOD
            self.sightings(driving)
        x, y, theta = self.ekf.state
        self.on_pose(float(x), float(y), self.sigma())
        if self.t >= self.next_log:
            self.next_log = self.t + 0.1
            P = self.ekf.P
            tx, ty, tth = self.truth
            self.log.write(f"{self.t:.2f},{x:.4f},{y:.4f},{theta:.4f},{math.sqrt(P[0, 0]):.4f},"
                           f"{math.sqrt(P[1, 1]):.4f},{math.sqrt(P[2, 2]):.4f},{self.used},{self.rejected},"
                           f"{w:.4f},{v:.3f},{v:.3f},{self.layer_name()},{tx:.4f},{ty:.4f},{tth:.4f}\n")

    def blind(self):
        return any(t0 <= self.t <= t1 for t0, t1 in self.dropout)

    def sightings(self, moving):
        if self.t - self.last_turn < MOTION_BLANK or self.blind():
            return
        if not moving and self.t - self.last_drive < MOTION_BLANK:
            return
        tx, ty, tth = self.truth
        for name, lm in self.cfg.ekf_landmarks.items():
            dx, dy = lm["position"][0] - tx, lm["position"][1] - ty
            r = math.hypot(dx, dy)
            b = wrap_angle(math.atan2(dy, dx) - tth)
            in_view = abs(wrap_angle(b - CAMERA_YAW)) <= CAMERA_HALF_FOV
            if "radius" in lm:  # HW2 object
                if self.rng.random() < P_FALSE_OBJECT:
                    fb = CAMERA_YAW + self.rng.uniform(-CAMERA_HALF_FOV, CAMERA_HALF_FOV)
                    self.fuse(lm["class"], self.rng.uniform(0.5, 3.0), fb, moving)
                if not (MIN_RANGE <= r <= OBJ_MAX_RANGE and in_view and self.rng.random() < P_DETECT):
                    continue
                rng = r * (1.0 + self.rng.normal(0, 0.04 * self.noise)) - OBJ_SHORT_PER_M * max(0.0, r - 2.0)
                bearing = b + self.rng.normal(0, math.radians(1.5) * self.noise)
                self.fuse(lm["class"], rng, bearing, moving)
                continue
            nx, ny = self.normals[name]
            incidence = math.acos(max(-1.0, min(1.0, -(dx * nx + dy * ny) / max(r, 1e-6))))
            if not (MIN_RANGE <= r <= MAX_RANGE and in_view
                    and incidence <= MAX_INCIDENCE and self.rng.random() < P_DETECT):
                continue
            rng = r * (1.0 + self.rng.normal(0, 0.02 * self.noise)) + (self.rng.normal(0, 0.03) if moving else 0)
            bearing = b + self.rng.normal(0, math.radians(1.0) * self.noise)
            self.fuse(lm["class"], rng, bearing, moving)

    def fuse(self, cls, rng, bearing, moving):
        if cls.startswith("tag_"):
            sigma_r, sigma_b = max(TAG_SIGMA_MIN, TAG_SIGMA_RANGE * rng), TAG_SIGMA_BEARING
        else:
            sigma_r, sigma_b = OBJ_SIGMA_RANGE * rng, OBJ_SIGMA_BEARING
        if moving:
            sigma_r = max(sigma_r, SIGMA_RANGE_MOVING)
        cands = [(n, self.cfg.landmarks[n]["position"], rng, bearing, sigma_r, sigma_b)
                 for n in self.instances[cls]]
        ranked = rank_matches(self.ekf, cands)
        if len(ranked) > 1 and ranked[1][0] <= GATE:
            return  # ambiguous
        name, position = ranked[0][1][0], ranked[0][1][1]
        if self.t - self.last_sighting.get(name, -10.0) < SIGHTING_PERIOD:
            return
        self.last_sighting[name] = self.t
        x, y, theta = self.ekf.state
        er = math.hypot(position[0] - x, position[1] - y)
        eb = wrap_angle(math.atan2(position[1] - y, position[0] - x) - theta)
        if abs(wrap_angle(eb - CAMERA_YAW)) > math.radians(65.0):
            return  # the rover skips matches to landmarks it cannot see (HW4 visibility check)
        ok = self.ekf.update(position, rng, bearing, sigma_r, sigma_b)
        self.used += ok
        self.rejected += not ok
        self.streak = 0 if ok else self.streak + 1
        self.max_streak = max(self.max_streak, self.streak)
        self.obs.write(f"{self.t:.2f},{name},{rng:.3f},{bearing:.4f},{er:.3f},{eb:.4f},{int(ok)}\n")

    def close(self):
        self.log.close()
        self.obs.close()
