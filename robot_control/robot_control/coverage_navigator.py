import argparse
import json
import math
import os
import time

import rclpy
from rclpy.utilities import remove_ros_args

from robot_control.coverage import Config, Controller, STEER_KP, pursuit_heading, steer, turn_steps
from robot_control.ekf import wrap_angle
from robot_control.ekf_navigator import (
    DRIVE_SPEED, DRIVE_TRIM, IMAGE_LATENCY, MAX_SIGMA, Abort, EkfNavigator)
from robot_control.waypoint_navigator import DRIVE_CMD, MAX_CORRECTION, SETTLE_TIME

# HW5: roomba-style coverage of a walled-off square, with only virtual walls.
#
# The pose comes from the HW4 EKF (gyro + commanded speed + AprilTag sightings).
# robot_control/coverage.py holds the behaviors: Halt > Relocalize > Fence > Cover > Home,
# a subsumption stack. This node only supplies the motion primitives they call
# (turn, look, guarded drive) and sweeps the coverage grid with each pose estimate.
#
#   ros2 launch landmark_detector camera_detector_launch.py           # terminal 1
#   ros2 run robot_control motor_control                              # terminal 2
#   ros2 run robot_control coverage_navigator --arena arena.json      # terminal 3
#   ros2 run robot_control coverage_navigator --arena arena.json --look-only
#
# Writes <prefix>_pose.csv, _obs.csv, _events.csv and _coverage.json.

# Rejected sightings in a row mean the estimate is too confident to accept the truth
# (HW5 test_01: 11 cm and 8 deg off at a lane end, sigma 4 cm). HW4 aborted here. A coverage
# run is minutes long, so instead the covariance is widened, which hands control to the
# Relocalize layer; only repeated failures abort.
INFLATE_XY = 0.08          # m added (in quadrature) to sigma x and sigma y
INFLATE_THETA = math.radians(10.0)
MAX_INFLATIONS = 4
HOLD_HEADING_WITHIN = 0.3  # m; closer than this, the bearing to the goal is too noisy to steer by
DRIVE_TIME_MARGIN = 2.5    # safety limit on one drive, as a multiple of the expected time


class CoverageNavigator(EkfNavigator):
    def __init__(self, stem, cfg, arena_path):
        super().__init__(stem, landmark_map=arena_path)
        self.cfg = cfg
        self.ctl = Controller(cfg, self, log=print)
        # Replace the HW4 pose log with one that also records the active layer
        self.pose_log.close()
        self.pose_log = open(stem + '_pose.csv', 'w')
        self.pose_log.write('t,x,y,theta,sx,sy,stheta,used,rejected,rate,left,right,layer\n')
        self.run_started = None
        self.steer_i = 0.0  # learned drive trim, see coverage.steer
        self.inflations = 0
        # Landmarks marked "ekf": false stay out of localization
        for name in [n for n, lm in cfg.landmarks.items() if not lm['ekf']]:
            self.landmarks.pop(name, None)
        self.instances = {}
        for name, lm in self.landmarks.items():
            self.instances.setdefault(lm['class'], []).append(name)
        print(f'EKF landmarks: {sorted(self.landmarks)}')

    # ---- robot interface for coverage.Controller ----
    def pose(self):
        return tuple(float(v) for v in self.ekf.state[:3])

    def sigma(self):
        return math.sqrt(self.ekf.P[0, 0] + self.ekf.P[1, 1])

    def elapsed(self):
        return 0.0 if self.run_started is None else time.time() - self.run_started

    def stopping_distance(self):
        # The pose lags the robot by the image latency, and it coasts on stopping
        return DRIVE_SPEED * (IMAGE_LATENCY + 0.1)

    def turn_to(self, target):
        for heading in turn_steps(float(self.ekf.state[2]), target):
            if abs(wrap_angle(heading - self.ekf.state[2])) > math.radians(5.0):
                self.turn_once(heading)

    def integrate(self, rate, dt):
        # HW4 treats 5 identical gyro samples as a frozen IMU and adds heading noise. With
        # the wheels stopped a constant reading is expected, and in HW5 run_01 this added
        # about 11 deg/s of heading sigma during every stop and look.
        if self.command == (0.0, 0.0):
            self.frozen = 0
        super().integrate(rate, dt)

    def drive_to(self, gx, gy, guard=lambda: False, origin=None):  # replaces the HW4 drive_to; run() is unused here
        """Drive to (gx, gy) on the EKF pose, as in HW4, but stop as soon as guard() says so."""
        sx, sy = self.ekf.state[:2]
        origin = (float(sx), float(sy)) if origin is None else origin
        leg = math.hypot(gx - sx, gy - sy)
        if leg < 1e-3:
            return 'arrived'
        hold, _ = pursuit_heading(sx, sy, origin, (gx, gy))
        end = time.time() + DRIVE_TIME_MARGIN * leg / DRIVE_SPEED + 1.0
        result = 'short'
        last = time.time()
        while rclpy.ok() and time.time() < end:
            if guard():
                result = 'preempted'
                break
            x, y = self.ekf.state[:2]
            heading, to_go = pursuit_heading(x, y, origin, (gx, gy))
            if to_go <= 0.0:  # passed the goal along the line
                result = 'arrived'
                break
            if math.hypot(gx - x, gy - y) > HOLD_HEADING_WITHIN:
                hold = heading
            err = wrap_angle(hold - self.ekf.state[2])
            now = time.time()
            corr, self.steer_i = steer(err, self.steer_i, min(now - last, 0.1), STEER_KP, MAX_CORRECTION)
            last = now
            self.send(DRIVE_CMD + DRIVE_TRIM - corr, DRIVE_CMD - DRIVE_TRIM + corr)
            rclpy.spin_once(self, timeout_sec=0.02)
        self.drive_for(SETTLE_TIME)
        return result

    def check_lost(self, name, ok):
        self.rejections = 0 if ok else self.rejections + 1
        if self.rejections < 3:
            return
        self.rejections = 0
        self.inflations += 1
        if self.inflations > MAX_INFLATIONS:
            raise Abort(f'sightings keep failing the gate ({self.inflations - 1} recoveries), last {name}')
        self.ekf.P[0, 0] += INFLATE_XY ** 2
        self.ekf.P[1, 1] += INFLATE_XY ** 2
        self.ekf.P[2, 2] += INFLATE_THETA ** 2
        print(f'  3 sightings in a row rejected (last {name}): widening the covariance '
              f'({self.inflations}/{MAX_INFLATIONS})')

    # look() comes from EkfNavigator: stop for LOOK_TIME and fuse sightings

    def log_pose(self):
        if not self.localizing:
            return
        x, y, theta = self.ekf.state[:3]
        P = self.ekf.P
        self.pose_log.write(f'{self.elapsed():.2f},{x:.4f},{y:.4f},{theta:.4f},'
                            f'{math.sqrt(P[0, 0]):.4f},{math.sqrt(P[1, 1]):.4f},'
                            f'{math.sqrt(P[2, 2]):.4f},{self.used},{self.rejected},'
                            f'{self.rate:.4f},{self.command[0]:.3f},{self.command[1]:.3f},'
                            f'{self.ctl.layer}\n')
        if self.run_started is not None:
            self.ctl.on_pose(float(x), float(y), self.sigma())
        if self.limits_on and self.sigma() > MAX_SIGMA:
            # Last resort; the Relocalize layer should act long before this
            raise Abort(f'position uncertainty over {MAX_SIGMA} m')

    def run_coverage(self):
        self.start_at(self.cfg.start)
        self.look()
        self.report('start')
        self.limits_on = True
        self.run_started = time.time()
        status = self.ctl.run()
        self.report('end')
        return status

    def write_results(self, stem, status):
        with open(stem + '_events.csv', 'w') as f:
            f.write('t,layer,action,result\n')
            for t, layer, action, result in self.ctl.events:
                f.write(f'{t:.2f},{layer},"{action}",{result}\n')
        summary = {**self.ctl.summary(), 'status': status, 'covariance_inflations': self.inflations,
                   'timeline': self.ctl.timeline, 'grid': self.ctl.grid.to_json()}
        with open(stem + '_coverage.json', 'w') as f:
            json.dump(summary, f)


def main(args=None):
    rclpy.init(args=args)
    parser = argparse.ArgumentParser(description='Roomba-style coverage with virtual walls.')
    parser.add_argument('--arena', required=True, help='HW5 arena JSON (size, start, landmarks)')
    parser.add_argument('--look-only', action='store_true', help='estimate the pose without driving')
    parser.add_argument('--log-prefix', help='output path prefix for the logs')
    parser.add_argument('--max-time', type=float, help='s; overrides max_time_s in the arena')
    opts = parser.parse_args(remove_ros_args(args=None)[1:])
    cfg = Config.read(opts.arena)
    if opts.max_time:
        cfg.max_time = opts.max_time

    stem = opts.log_prefix
    if stem is None:
        folder = os.path.expanduser('~/hw5_runs')
        os.makedirs(folder, exist_ok=True)
        stem = os.path.join(folder, time.strftime('%m%d_%H%M%S'))
    node = CoverageNavigator(stem, cfg, opts.arena)
    status, code = 'interrupted', 0
    try:
        if opts.look_only:
            node.look_only([cfg.start])
        else:
            status = node.run_coverage()
            code = 0 if status == 'completed' else 1
    except KeyboardInterrupt:
        code = 130
    except Abort as e:
        status, code = f'aborted: {e}', 1
        print(f'ABORT: {e}')
    finally:
        node.limits_on = False
        node.drive_for(0.2)  # make sure the robot stops
        if not opts.look_only:
            node.write_results(stem, status)
            s = node.ctl.summary()
            print(f'Coverage: {100 * s["coverage_guaranteed_rect"]:.1f}% of the guaranteed area, '
                  f'{100 * s["coverage_arena"]:.1f}% of the arena, {s["elapsed_s"]:.0f} s, {status}')
        node.pose_log.close()
        node.obs_log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(f'Logs: {stem}_pose.csv, _obs.csv, _events.csv, _coverage.json')
    return code


if __name__ == '__main__':
    raise SystemExit(main())
