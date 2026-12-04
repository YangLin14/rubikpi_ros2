"""Roomba-style coverage: arena geometry, lane plan, coverage grid and a subsumption controller.

There are no ROS imports here, so the same controller drives the rover
(coverage_navigator.py) and the offline simulator (docs/hw5/hw5_sim.py).

World frame: origin at one corner of the arena, +x and +y along its walls, meters
and radians. The pose is the robot's turning center.

Nothing detects walls, so the walls are virtual: three nested rectangles, all
inset from the arena edge.

    fence   inset robot_radius + fence_margin. The estimate must stay inside it.
            Leaving it triggers the Fence layer, which drives back in.
    safe    inset robot_radius + tracking_margin. All goals lie inside it, so the
            gap between safe and fence absorbs tracking error without alarms.
    covered safe grown by tool_width / 2 - cross_track. Every point in it is
            covered when lanes are spaced tool_width - 2 * cross_track apart and
            the real path stays within cross_track of the planned lane.

Subsumption layers, highest priority first. The first active layer acts. While a
lower layer drives, the higher layers' interrupt checks run on every control tick
and stop the drive at once:

    0 Halt        time limit reached, or localization lost      -> stop
    1 Relocalize  position sigma too high                       -> stop, look, turn to landmarks
    2 Fence       estimate outside the virtual fence            -> drive back inside
    3 Cover       boustrophedon lanes, then uncovered cells     -> drive
    4 Home        everything covered                            -> return to the start pose
"""

import json
import math

import numpy as np

FT = 0.3048

# Driving
GOAL_TOLERANCE = 0.08      # m; a goal this close counts as reached
TURN_FIRST_ABOVE = math.radians(15.0)  # smaller heading errors are steered out while driving
MAX_SHORT = 3              # drives that stop short of one goal before it is skipped
MAX_PREEMPT = 4            # interruptions of one goal before it is skipped
SAFE_SHRINK = 0.05         # m; Fence drives back to this far inside the safe rectangle
PURSUIT_LOOKAHEAD = 0.5    # m; drives steer to the point this far ahead on the lane line
# Heading gain for coverage drives (wheel command per rad). The HW4 value, 0.3, gives a
# heading time constant near 4 s, about 1.2 m of travel, and pure pursuit then weaves
# across the lane. Simulated sweep over gain x lookahead: 0.9 / 0.5 m holds the lane
# within 2.4 cm (95th percentile), against 6.4 cm at 0.3 / 0.35 m.
STEER_KP = 0.9
# The HW4 heading controller is proportional only, so a constant pull (floor, wheel wear,
# DRIVE_TRIM off) leaves a steady heading error and the robot drifts off long lanes. A
# slow integral term learns the remaining trim; it is kept from one drive to the next.
STEER_KI = 0.05            # wheel command per rad of heading error per second
STEER_I_MAX = 0.06         # wheel command; at most this much learned trim

# Relocalize
RELEASE_FRACTION = 0.75    # hysteresis: release below this fraction of the trigger sigma
MAX_RELOCALIZE = 6         # look / turn attempts before localization counts as lost
INTERRUPT_FACTOR = 1.3     # a drive is cut only above this multiple of the trigger sigma

# Cleanup after the lanes
MAX_CELL_TRIES = 2         # visits to one uncovered cell before it is given up
CELL_LOOKAHEAD = 0.10      # m; drives this far past a cleanup cell so its far side is swept

# Camera, for choosing where to look when relocalizing
CAMERA_HALF_FOV = math.radians(45.0)  # conservative: the detector loses tags near the edge
CAMERA_YAW = math.radians(7.0)
VIEW_MAX_RANGE = 2.5       # m; a 15 cm tag is detected reliably up to about this range
VIEW_MIN_RANGE = 0.25


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def inset(size, d):
    return (d, d, size[0] - d, size[1] - d)


def inside(rect, x, y):
    return rect[0] <= x <= rect[2] and rect[1] <= y <= rect[3]


def clamp(rect, x, y):
    return (min(max(x, rect[0]), rect[2]), min(max(y, rect[1]), rect[3]))


def grow(rect, d):
    return (rect[0] - d, rect[1] - d, rect[2] + d, rect[3] + d)


def area(rect):
    return max(0.0, rect[2] - rect[0]) * max(0.0, rect[3] - rect[1])


class Config:
    """Arena and tuning from the HW5 arena JSON (see docs/hw5/arena.example.json)."""

    def __init__(self, raw):
        self.kind = raw.get('kind', 'example')
        self.size = tuple(float(v) for v in raw['size_m'])
        self.start = tuple(float(v) for v in raw['start'])
        self.landmarks = {}
        for name, item in raw['landmarks'].items():
            lm = {'class': item.get('class', name), 'position': [float(v) for v in item['position']]}
            if 'radius' in item:
                lm['radius'] = float(item['radius'])
            for key in ('wall', 'figure'):  # optional notes for the plots and report
                if key in item:
                    lm[key] = str(item[key])
            # "ekf": false keeps a landmark on the plots but out of localization. On the
            # rover the YOLO objects read short past 2 m and fire false positives (HW5 test_01).
            lm['ekf'] = bool(item.get('ekf', True))
            self.landmarks[name] = lm
        self.robot_radius = float(raw.get('robot_radius_m', 0.16))
        self.tracking_margin = float(raw.get('tracking_margin_m', 0.10))
        self.fence_margin = float(raw.get('fence_margin_m', 0.03))
        self.tool_width = float(raw.get('tool_width_m', 0.20))
        self.cross_track = float(raw.get('cross_track_m', 0.04))
        self.cell = float(raw.get('cell_m', 0.05))
        self.sigma_relocalize = float(raw.get('sigma_relocalize_m', 0.06))
        # Cells count as covered only while the estimate is this good. Above the
        # Relocalize trigger, so the short sigma rises while driving do not leave holes.
        self.mark_sigma = float(raw.get('mark_sigma_m', 1.3 * self.sigma_relocalize))
        self.max_time = float(raw.get('max_time_s', 900.0))
        self.coverage_goal = float(raw.get('coverage_goal', 0.97))
        self.max_cleanup = int(raw.get('max_cleanup_goals', 30))
        self.return_home = bool(raw.get('return_home', True))
        # Lanes run along x or y. 'auto' picks the longer side: fewer, longer lanes, fewer turns.
        self.lane_axis = raw.get('lane_axis', 'auto')
        if self.lane_axis == 'auto':
            self.lane_axis = 'y' if self.size[1] > self.size[0] else 'x'
        if self.lane_axis not in ('x', 'y'):
            raise ValueError("lane_axis must be 'x', 'y' or 'auto'")
        self.validate()

    @property
    def ekf_landmarks(self):
        return {k: v for k, v in self.landmarks.items() if v['ekf']}

    @classmethod
    def read(cls, path):
        with open(path) as f:
            return cls(json.load(f))

    def validate(self):
        if min(self.size) <= 0:
            raise ValueError('size_m must be positive')
        if not 0 <= self.fence_margin < self.tracking_margin:
            raise ValueError('need 0 <= fence_margin_m < tracking_margin_m')
        if not 0 <= self.cross_track < self.tool_width / 2:
            raise ValueError('need 0 <= cross_track_m < tool_width_m / 2')
        if min(self.size) <= 2 * (self.robot_radius + self.tracking_margin):
            raise ValueError('arena too small for the robot and its margin')
        if not inside(self.safe, *self.start[:2]):
            raise ValueError(f'start {self.start[:2]} is outside the safe rectangle {self.safe}')
        if not any(lm['ekf'] for lm in self.landmarks.values()):
            raise ValueError('give at least one landmark used by the EKF')

    @property
    def fence(self):
        return inset(self.size, self.robot_radius + self.fence_margin)

    @property
    def safe(self):
        return inset(self.size, self.robot_radius + self.tracking_margin)

    @property
    def spacing(self):
        """Largest lane spacing that still leaves no gap with cross_track error."""
        return self.tool_width - 2 * self.cross_track

    @property
    def guaranteed(self):
        return grow(self.safe, self.tool_width / 2 - self.cross_track)


def plan_lanes(cfg):
    """Boustrophedon lanes along cfg.lane_axis, from the corner of the safe rectangle
    nearest the start.

    Returns [(x, y, kind)], kind 'lane' for the end of a lane and 'shift' for the
    step to the next one, and the lane spacing actually used (<= cfg.spacing).
    """
    x0, y0, x1, y1 = cfg.safe
    sx, sy = cfg.start[:2]
    swap = cfg.lane_axis == 'y'
    if swap:  # plan in swapped coordinates, then swap back
        x0, y0, x1, y1, sx, sy = y0, x0, y1, x1, sy, sx
    n = max(1, math.ceil((y1 - y0) / cfg.spacing - 1e-9))
    spacing = (y1 - y0) / n
    xs = (x0, x1) if abs(sx - x0) <= abs(sx - x1) else (x1, x0)
    ys = [y0 + i * spacing for i in range(n + 1)]
    if abs(sy - y1) < abs(sy - y0):
        ys.reverse()
    points = []
    for i, y in enumerate(ys):
        a, b = xs if i % 2 == 0 else xs[::-1]
        points.append((a, y, 'shift' if i else 'lane'))
        points.append((b, y, 'lane'))
    if swap:
        points = [(y, x, kind) for x, y, kind in points]
    return points, spacing


def guarantee(cfg, speed=0.31, turn_time=3.5, look_time=1.5):
    """Coverage bound and expected run time of the lane plan (see the report)."""
    lanes, spacing = plan_lanes(cfg)
    length = sum(math.dist(a[:2], b[:2]) for a, b in zip(lanes, lanes[1:]))
    length += math.dist(cfg.start[:2], lanes[0][:2])
    turns = len(lanes)  # about one turn per waypoint
    W, H = cfg.size
    covered = cfg.guaranteed
    return {
        'lanes': len(lanes) // 2,
        'spacing_m': spacing,
        'max_spacing_m': cfg.spacing,
        'path_length_m': length,
        'turns': turns,
        'expected_time_s': length / speed + turns * (turn_time + look_time),
        'safe_rect_m': list(cfg.safe),
        'fence_rect_m': list(cfg.fence),
        'guaranteed_rect_m': list(covered),
        'guaranteed_fraction_of_arena': area(covered) / (W * H),
        'unreachable_band_m': cfg.robot_radius + cfg.tracking_margin - cfg.tool_width / 2 + cfg.cross_track,
    }


class CoverageGrid:
    """Cells of the whole arena, marked when the tool footprint (a disk of
    tool_width / 2 around the turning center) passes over their center."""

    def __init__(self, size, cell, radius):
        self.size, self.cell, self.radius = size, cell, radius
        self.nx, self.ny = math.ceil(size[0] / cell), math.ceil(size[1] / cell)
        self.hits = np.zeros((self.nx, self.ny), dtype=np.int32)
        self.cx = (np.arange(self.nx) + 0.5) * cell
        self.cy = (np.arange(self.ny) + 0.5) * cell
        self.last = None

    def center(self, i, j):
        return (float(self.cx[i]), float(self.cy[j]))

    def mark_point(self, x, y):
        r = self.radius
        i0, i1 = max(0, int((x - r) / self.cell)), min(self.nx - 1, int((x + r) / self.cell))
        j0, j1 = max(0, int((y - r) / self.cell)), min(self.ny - 1, int((y + r) / self.cell))
        if i0 > i1 or j0 > j1:
            return
        dx = self.cx[i0:i1 + 1, None] - x
        dy = self.cy[None, j0:j1 + 1] - y
        self.hits[i0:i1 + 1, j0:j1 + 1] += (dx * dx + dy * dy <= r * r)

    def mark(self, x, y, max_gap=0.3):
        """Sweep from the last marked point to (x, y). A jump over max_gap (an EKF
        correction, or a pause in marking) is not swept, only the new point marked."""
        if self.last is not None:
            gap = math.dist(self.last, (x, y))
            if gap < self.cell / 2:
                return
            if gap <= max_gap:
                steps = int(gap / (self.cell / 2))
                for k in range(1, steps):
                    t = k / steps
                    self.mark_point(self.last[0] + t * (x - self.last[0]), self.last[1] + t * (y - self.last[1]))
        self.mark_point(x, y)
        self.last = (x, y)

    def lift(self):
        """Stop sweeping: the next mark starts a new stroke."""
        self.last = None

    def mask(self, rect):
        return ((self.cx[:, None] >= rect[0]) & (self.cx[:, None] <= rect[2])
                & (self.cy[None, :] >= rect[1]) & (self.cy[None, :] <= rect[3]))

    def fraction(self, rect=None):
        m = np.ones_like(self.hits, dtype=bool) if rect is None else self.mask(rect)
        total = int(m.sum())
        return float(((self.hits > 0) & m).sum()) / total if total else 0.0

    def uncovered(self, rect):
        return [(int(i), int(j)) for i, j in zip(*np.nonzero((self.hits == 0) & self.mask(rect)))]

    def to_json(self):
        return {'cell_m': self.cell, 'size_m': list(self.size), 'radius_m': self.radius,
                'hits': self.hits.T.tolist()}  # rows are y


def pursuit_heading(x, y, origin, goal, lookahead=PURSUIT_LOOKAHEAD):
    """Heading to steer by to follow the line origin -> goal (pure pursuit), and the
    distance still to go along it. Steering back onto the lane line, rather than
    straight at the goal, is what keeps the cross-track error small."""
    ax, ay = origin
    gx, gy = goal
    leg = math.hypot(gx - ax, gy - ay)
    if leg < 1e-6:
        return math.atan2(gy - y, gx - x), math.hypot(gx - x, gy - y)
    ux, uy = (gx - ax) / leg, (gy - ay) / leg
    s = (x - ax) * ux + (y - ay) * uy
    t = min(max(s, 0.0) + lookahead, leg)
    px, py = ax + t * ux, ay + t * uy
    if math.hypot(px - x, py - y) < 1e-6:
        px, py = gx, gy
    return math.atan2(py - y, px - x), leg - s


def cross_track(x, y, origin, goal):
    ax, ay = origin
    gx, gy = goal
    leg = math.hypot(gx - ax, gy - ay)
    if leg < 1e-6:
        return math.hypot(x - gx, y - gy)
    return abs((x - ax) * (gy - ay) - (y - ay) * (gx - ax)) / leg


def turn_steps(current, target, split_above=math.radians(150.0)):
    """Headings to turn through. A turn near 180 deg is split in two: with a difference of
    exactly +-pi, the sign that picks the direction and the sign in the stop test can
    disagree, and the turn loop then exits at once (HW5 run_01 aborted this way)."""
    d = wrap_angle(target - current)
    if abs(d) > split_above:
        return [wrap_angle(current + math.copysign(math.pi / 2, d)), target]
    return [target]


def steer(err, integral, dt, kp, max_correction):
    """PI heading correction (wheel command, + turns left) and the updated integral."""
    integral = max(-STEER_I_MAX, min(STEER_I_MAX, integral + STEER_KI * err * dt))
    return max(-max_correction, min(max_correction, kp * err + integral)), integral


class Action:
    def __init__(self, kind, target=None, heading=None, note='', origin=None):
        self.kind, self.target, self.heading, self.note = kind, target, heading, note
        self.origin = origin  # start of the line a drive should follow; None: from where it is

    def __repr__(self):
        where = f' {self.target[0]:.2f},{self.target[1]:.2f}' if self.target else ''
        turn = f' {math.degrees(self.heading):+.0f}deg' if self.heading is not None else ''
        return f'{self.kind}{where}{turn} {self.note}'.strip()


class Layer:
    name = 'layer'

    def __init__(self, ctl):
        self.ctl = ctl

    def active(self) -> bool:
        return False

    def interrupt(self) -> bool:
        """Checked on every tick while a lower layer drives. True stops the drive."""
        return False

    def act(self):
        raise NotImplementedError

    def outcome(self, action, result):
        pass


class Halt(Layer):
    name = 'halt'

    def active(self):
        return self.reason() is not None

    def interrupt(self):
        return self.active()

    def reason(self):
        if self.ctl.robot.elapsed() > self.ctl.cfg.max_time:
            return f'time limit {self.ctl.cfg.max_time:.0f} s'
        if self.ctl.lost:
            return 'localization lost'
        return None

    def act(self):
        return Action('abort', note=self.reason() or '')


class Relocalize(Layer):
    """Stand still and look; if that is not enough, face the most landmarks and look."""
    name = 'relocalize'

    def __init__(self, ctl):
        super().__init__(ctl)
        self.engaged = False
        self.attempts = 0
        self.tried = []

    def active(self):
        sigma = self.ctl.robot.sigma()
        trigger = self.ctl.cfg.sigma_relocalize
        if self.engaged and sigma < RELEASE_FRACTION * trigger:
            self.engaged, self.attempts, self.tried = False, 0, []
        elif not self.engaged and sigma > trigger:
            self.engaged = True
        return self.engaged

    def interrupt(self):
        return self.ctl.robot.sigma() > INTERRUPT_FACTOR * self.ctl.cfg.sigma_relocalize

    def act(self):
        self.attempts += 1
        if self.attempts > MAX_RELOCALIZE:
            self.ctl.lost = True
            return Action('look', note='giving up')
        if self.attempts == 1:
            return Action('look', note='still')
        heading = best_view(self.ctl.cfg, self.ctl.robot.pose(), self.tried)
        self.tried.append(heading)
        return Action('turn_look', heading=heading, note=f'attempt {self.attempts}')


def visible_landmarks(cfg, pose, heading=None):
    x, y, theta = pose
    heading = theta if heading is None else heading
    seen = []
    for name, lm in cfg.ekf_landmarks.items():
        dx, dy = lm['position'][0] - x, lm['position'][1] - y
        r = math.hypot(dx, dy)
        b = wrap_angle(math.atan2(dy, dx) - heading - CAMERA_YAW)
        if VIEW_MIN_RANGE <= r <= VIEW_MAX_RANGE and abs(b) <= CAMERA_HALF_FOV:
            seen.append((r, name))
    return sorted(seen)


def best_view(cfg, pose, tried=(), step=math.radians(30.0)):
    """Heading that shows the most landmarks (nearest first on a tie), avoiding ones tried."""
    def score(h):
        seen = visible_landmarks(cfg, pose, h)
        near = sum(1.0 / max(r, 0.3) for r, _ in seen)
        penalty = sum(1 for t in tried if abs(wrap_angle(h - t)) < step)
        return (len(seen) - 3 * penalty, near)
    headings = [wrap_angle(pose[2] + k * step) for k in range(int(round(2 * math.pi / step)))]
    return max(headings, key=score)


class Fence(Layer):
    """The virtual wall. Fires when the estimate leaves the fence rectangle, or will
    within the stopping distance, and drives straight back into the safe rectangle."""
    name = 'fence'

    def __init__(self, ctl):
        super().__init__(ctl)
        self.events = 0
        self.tripped = False  # set by an interrupt, so the bounce happens even if still inside

    def outside(self, lookahead=0.0):
        x, y, theta = self.ctl.robot.pose()
        fence = self.ctl.cfg.fence
        if not inside(fence, x, y):
            return True
        if lookahead > 0.0:
            ax, ay = x + lookahead * math.cos(theta), y + lookahead * math.sin(theta)
            return not inside(fence, ax, ay)
        return False

    def active(self):
        return self.tripped or self.outside()

    def interrupt(self):
        # Look ahead by the stopping distance, but never past the current goal, which
        # is inside the safe rectangle and so already inside the fence.
        ahead = min(self.ctl.robot.stopping_distance(), self.ctl.remaining())
        if self.outside(ahead):
            self.events += 1
            self.tripped = True
            return True
        return False

    def act(self):
        self.tripped = False
        x, y, _ = self.ctl.robot.pose()
        target = clamp(grow(self.ctl.cfg.safe, -SAFE_SHRINK), x, y)
        return Action('drive', target=target, note='back inside')


class Cover(Layer):
    """Boustrophedon lanes, then the nearest uncovered cells until the goal fraction."""
    name = 'cover'

    def __init__(self, ctl):
        super().__init__(ctl)
        self.lanes, self.spacing = plan_lanes(ctl.cfg)
        self.index = 0
        self.short = self.preempted = 0
        self.skipped = []
        self.cell_tries = {}
        self.cleanup_goals = 0
        self.cell = None
        self.finished = False

    def coverage(self):
        return self.ctl.grid.fraction(self.ctl.cfg.guaranteed)

    def active(self):
        return not self.finished

    def next_cell(self):
        if self.coverage() >= self.ctl.cfg.coverage_goal or self.cleanup_goals >= self.ctl.cfg.max_cleanup:
            return None
        x, y, _ = self.ctl.robot.pose()
        grid = self.ctl.grid
        best = None
        for i, j in grid.uncovered(self.ctl.cfg.guaranteed):
            if self.cell_tries.get((i, j), 0) >= MAX_CELL_TRIES:
                continue
            d = math.dist((x, y), grid.center(i, j))
            if best is None or d < best[0]:
                best = (d, (i, j))
        return best and best[1]

    def act(self):
        if self.index < len(self.lanes):
            gx, gy, kind = self.lanes[self.index]
            origin = self.lanes[self.index - 1][:2] if self.index else None
            return Action('drive', target=(gx, gy), origin=origin,
                          note=f'{kind} {self.index + 1}/{len(self.lanes)}')
        self.cell = self.next_cell()
        if self.cell is None:
            self.finished = True
            return Action('noop', note=f'coverage {100 * self.coverage():.1f}%')
        self.cleanup_goals += 1
        self.cell_tries[self.cell] = self.cell_tries.get(self.cell, 0) + 1
        cx, cy = self.ctl.grid.center(*self.cell)
        x, y, _ = self.ctl.robot.pose()
        # Aim a little past the cell, so the drive sweeps over it rather than stopping short
        d = math.dist((x, y), (cx, cy))
        if d > 1e-6:
            cx, cy = cx + CELL_LOOKAHEAD * (cx - x) / d, cy + CELL_LOOKAHEAD * (cy - y) / d
        target = clamp(self.ctl.cfg.safe, cx, cy)
        return Action('drive', target=target, note=f'cleanup cell {self.cell}')

    def outcome(self, action, result):
        if self.index >= len(self.lanes) or action.kind != 'drive':
            return
        advance = False
        if result == 'arrived':
            advance = True
        elif result == 'preempted':
            self.preempted += 1
            advance = self.preempted >= MAX_PREEMPT
        else:
            self.short += 1
            advance = self.short >= MAX_SHORT
        if advance:
            if result != 'arrived':
                self.skipped.append(self.index)
            self.index += 1
            self.short = self.preempted = 0


class Home(Layer):
    name = 'home'

    def __init__(self, ctl):
        super().__init__(ctl)
        self.stage = 0 if ctl.cfg.return_home else 2

    def active(self):
        return self.stage < 2

    def act(self):
        sx, sy, sth = self.ctl.cfg.start
        if self.stage == 0:
            return Action('drive', target=clamp(self.ctl.cfg.safe, sx, sy), note='home')
        return Action('turn', heading=sth, note='home heading')

    def outcome(self, action, result):
        if result in ('arrived', 'done') or (action.kind == 'drive' and result == 'short'):
            self.stage += 1


class Controller:
    """Runs the layers on a robot. The robot provides:

    pose() -> (x, y, theta)       sigma() -> m        elapsed() -> s
    stopping_distance() -> m      turn_to(heading)    look()
    drive_to(x, y, guard, origin) -> 'arrived' | 'short' | 'preempted'
        follows the line origin -> (x, y) (from the current position if origin is
        None); guard() is called every control tick and returns True to stop.

    The robot calls on_pose(x, y, sigma) every pose update so the grid is swept.
    """

    def __init__(self, cfg, robot, log=print):
        self.cfg, self.robot, self.log = cfg, robot, log
        self.grid = CoverageGrid(cfg.size, cfg.cell, cfg.tool_width / 2)
        self.lost = False
        self.goal = None
        self.layer = 'start'
        self.layers = [Halt(self), Relocalize(self), Fence(self), Cover(self), Home(self)]
        self.events = []      # (t, layer, action, result)
        self.timeline = []    # (t, coverage of the guaranteed rectangle, of the arena)
        self.status = 'running'

    @property
    def cover(self):
        return self.layers[3]

    def on_pose(self, x, y, sigma):
        if sigma <= self.cfg.mark_sigma:
            self.grid.mark(x, y)
        else:
            self.grid.lift()
        t = self.robot.elapsed()
        if not self.timeline or t - self.timeline[-1][0] >= 1.0:
            self.timeline.append((t, self.grid.fraction(self.cfg.guaranteed), self.grid.fraction()))

    def remaining(self):
        """Distance to the goal along the current heading (never negative)."""
        if self.goal is None:
            return 0.0
        x, y, theta = self.robot.pose()
        return max(0.0, (self.goal[0] - x) * math.cos(theta) + (self.goal[1] - y) * math.sin(theta))

    def select(self):
        for level, layer in enumerate(self.layers):
            if layer.active():
                return level, layer
        return None, None

    def guard(self, level):
        def check():
            for layer in self.layers[:level]:
                if layer.interrupt():
                    self.log(f'  interrupted by {layer.name}')
                    return True
            return False
        return check

    def execute(self, level, action):
        robot = self.robot
        if action.kind == 'look':
            robot.look()
            return 'done'
        if action.kind == 'turn':
            robot.turn_to(action.heading)
            return 'done'
        if action.kind == 'turn_look':
            robot.turn_to(action.heading)
            robot.look()
            return 'done'
        if action.kind != 'drive':
            return 'done'
        gx, gy = action.target
        x, y, theta = robot.pose()
        if math.dist((x, y), (gx, gy)) < GOAL_TOLERANCE:
            return 'arrived'
        guard = self.guard(level)
        direction = math.atan2(gy - y, gx - x)
        if abs(wrap_angle(direction - theta)) > TURN_FIRST_ABOVE:
            robot.turn_to(direction)
            if guard():
                return 'preempted'
        self.goal = (gx, gy)
        try:
            result = robot.drive_to(gx, gy, guard, action.origin)
        finally:
            self.goal = None
        if result == 'preempted':
            return result
        x, y, _ = robot.pose()
        return 'arrived' if math.dist((x, y), (gx, gy)) < GOAL_TOLERANCE else 'short'

    def run(self):
        x, y, _ = self.robot.pose()
        self.on_pose(x, y, self.robot.sigma())
        while True:
            level, layer = self.select()
            if layer is None:
                self.status = 'completed'
                break
            action = layer.act()
            if layer.name != self.layer:
                self.log(f'[{self.robot.elapsed():6.1f} s] layer -> {layer.name}')
                self.layer = layer.name
            if action.kind == 'abort':
                self.status = f'aborted: {action.note}'
                self.events.append((self.robot.elapsed(), layer.name, repr(action), 'abort'))
                self.log(f'  HALT: {action.note}')
                break
            if action.kind == 'noop':
                self.events.append((self.robot.elapsed(), layer.name, repr(action), 'done'))
                self.log(f'  {layer.name}: {action.note}')
                continue
            self.log(f'  {layer.name}: {action!r}')
            result = self.execute(level, action)
            layer.outcome(action, result)
            self.events.append((self.robot.elapsed(), layer.name, repr(action), result))
        x, y, _ = self.robot.pose()
        self.timeline.append((self.robot.elapsed(), self.grid.fraction(self.cfg.guaranteed), self.grid.fraction()))
        return self.status

    def summary(self):
        cover = self.cover
        return {
            'status': self.status,
            'elapsed_s': self.robot.elapsed(),
            'coverage_guaranteed_rect': self.grid.fraction(self.cfg.guaranteed),
            'coverage_arena': self.grid.fraction(),
            'lanes_planned': len(cover.lanes),
            'lane_waypoints_skipped': cover.skipped,
            'cleanup_goals': cover.cleanup_goals,
            'fence_interrupts': self.layers[2].events,
            'layer_counts': {layer.name: sum(1 for e in self.events if e[1] == layer.name)
                             for layer in self.layers},
        }
