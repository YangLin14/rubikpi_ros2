import math

from robot_control.coverage import (
    Config, Controller, CoverageGrid, best_view, cross_track, guarantee, inside, plan_lanes,
    pursuit_heading, steer, turn_steps, visible_landmarks)

W = 3.048


def config(**overrides):
    raw = {
        'size_m': [W, W], 'start': [0.4, 0.4, 0.0],
        'landmarks': {'tag_0': {'position': [1.5, 0.0]}, 'tag_1': {'position': [W, 1.5]},
                      'tag_2': {'position': [1.5, W]}, 'tag_3': {'position': [0.0, 1.5]}},
    }
    raw.update(overrides)
    return Config(raw)


class FakeRobot:
    """Perfect robot: goes exactly where it is told."""

    def __init__(self, cfg, sigma=0.02):
        self.x, self.y, self.th = cfg.start
        self.t = 0.0
        self.s = sigma
        self.on_pose = lambda x, y, s: None

    def pose(self):
        return self.x, self.y, self.th

    def sigma(self):
        return self.s

    def elapsed(self):
        return self.t

    def stopping_distance(self):
        return 0.1

    def turn_to(self, h):
        self.th = h
        self.t += 1.0

    def look(self):
        self.t += 1.5

    def drive_to(self, gx, gy, guard, origin=None):
        n = max(1, int(math.dist((self.x, self.y), (gx, gy)) / 0.02))
        x0, y0 = self.x, self.y
        for k in range(1, n + 1):
            self.x, self.y = x0 + (gx - x0) * k / n, y0 + (gy - y0) * k / n
            self.t += 0.02 / 0.31
            self.on_pose(self.x, self.y, self.s)
            if guard():
                return 'preempted'
        return 'arrived'


def run(cfg, robot):
    ctl = Controller(cfg, robot, log=lambda *a: None)
    robot.on_pose = ctl.on_pose
    return ctl, ctl.run()


def test_lane_spacing_leaves_no_gap():
    cfg = config()
    lanes, spacing = plan_lanes(cfg)
    assert spacing <= cfg.tool_width - 2 * cfg.cross_track + 1e-9
    ys = sorted({round(p[1], 6) for p in lanes})
    assert math.isclose(ys[0], cfg.safe[1]) and math.isclose(ys[-1], cfg.safe[3])
    assert all(inside(cfg.safe, x, y) for x, y, _ in lanes)
    # The first lane starts at the safe corner nearest the start
    assert math.dist(lanes[0][:2], cfg.start[:2]) == min(
        math.dist((x, y), cfg.start[:2]) for x in (cfg.safe[0], cfg.safe[2]) for y in (cfg.safe[1], cfg.safe[3]))


def test_lanes_follow_the_long_side():
    cfg = config(size_m=[2.0, 3.0], start=[0.4, 0.4, 1.5708])
    lanes, spacing = plan_lanes(cfg)
    assert cfg.lane_axis == 'y'
    for a, b in zip(lanes, lanes[1:]):
        if b[2] == 'lane':
            assert math.isclose(a[0], b[0]) and abs(b[1] - a[1]) > 2.0
    assert all(inside(cfg.safe, x, y) for x, y, _ in lanes)
    robot = FakeRobot(cfg)
    ctl, status = run(cfg, robot)
    assert status == 'completed' and ctl.grid.fraction(cfg.guaranteed) == 1.0


def test_guarantee_numbers():
    g = guarantee(config())
    assert 0.7 < g['guaranteed_fraction_of_arena'] < 0.8
    assert g['spacing_m'] <= g['max_spacing_m']


def test_perfect_robot_covers_guaranteed_area_and_goes_home():
    cfg = config()
    robot = FakeRobot(cfg)
    ctl, status = run(cfg, robot)
    assert status == 'completed'
    assert ctl.grid.fraction(cfg.guaranteed) == 1.0
    assert math.dist(robot.pose()[:2], cfg.start[:2]) < 1e-6


def test_lanes_offset_by_cross_track_still_cover():
    """The guarantee: every lane shifted by up to cross_track still covers the rectangle."""
    cfg = config()
    lanes, _ = plan_lanes(cfg)
    grid = CoverageGrid(cfg.size, 0.01, cfg.tool_width / 2)
    for k, (a, b) in enumerate(zip(lanes, lanes[1:])):
        if b[2] != 'lane':
            continue
        off = cfg.cross_track * (1 if k % 4 == 0 else -1)  # worst case: neighbors pushed apart
        grid.lift()
        for t in range(101):
            x = a[0] + (b[0] - a[0]) * t / 100
            grid.mark(x, a[1] + off)
    # The ends of the lanes are covered only when the along-track overshoot is also within
    # cross_track, so test the band between the first and last lane
    inner = (cfg.safe[0] + 0.02, cfg.safe[1], cfg.safe[2] - 0.02, cfg.safe[3])
    assert grid.fraction(inner) == 1.0


def test_fence_interrupts_drive_toward_wall():
    cfg = config()
    robot = FakeRobot(cfg)
    ctl = Controller(cfg, robot, log=lambda *a: None)
    robot.on_pose = ctl.on_pose
    robot.x, robot.y, robot.th = 1.5, 1.5, -math.pi / 2
    ctl.goal = (1.5, -1.0)  # a goal past the wall, as a stray estimate would produce
    result = robot.drive_to(1.5, -1.0, ctl.guard(3))
    assert result == 'preempted'
    assert robot.y > cfg.fence[1] - 0.03
    level, layer = ctl.select()
    assert layer.name == 'fence'


def test_relocalize_has_priority_and_gives_up():
    cfg = config()
    robot = FakeRobot(cfg, sigma=0.5)
    ctl, status = run(cfg, robot)
    assert status.startswith('aborted') and 'lost' in status
    assert ctl.grid.fraction() == 0.0  # nothing is marked with a bad estimate


def test_best_view_faces_landmarks():
    cfg = config()
    pose = (0.4, 1.5, 0.0)
    h = best_view(cfg, pose)
    most = max(len(visible_landmarks(cfg, pose, math.radians(d))) for d in range(0, 360, 5))
    assert len(visible_landmarks(cfg, pose, h)) == most > 0


def test_pursuit_steers_back_to_lane():
    h, to_go = pursuit_heading(1.0, 0.1, (0.0, 0.0), (3.0, 0.0), lookahead=0.5)
    assert h < 0 and math.isclose(to_go, 2.0)
    assert math.isclose(cross_track(1.0, 0.1, (0.0, 0.0), (3.0, 0.0)), 0.1)


def test_steer_integral_is_bounded():
    corr, integral = 0.0, 0.0
    for _ in range(10000):
        corr, integral = steer(0.5, integral, 0.05, 0.9, 0.1)
    assert corr == 0.1 and integral <= 0.06 + 1e-12


def test_half_turn_is_split():
    steps = turn_steps(math.radians(-3.0), math.radians(177.0))
    assert len(steps) == 2
    assert all(abs(math.remainder(b - a, 2 * math.pi)) < math.radians(150) for a, b in
               zip([math.radians(-3.0)] + steps, steps))
    assert turn_steps(0.0, 1.0) == [1.0]
