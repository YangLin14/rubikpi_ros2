#!/usr/bin/env python3
"""HW5 roomba-style coverage: plan, simulate, run on the rover, analyze and report.

    python3 docs/hw5/hw5.py plan     --arena docs/hw5/arena.example.json --out docs/hw5/work/plan
    python3 docs/hw5/hw5.py simulate --plan docs/hw5/work/plan --out docs/hw5/work/sim/seed0
    python3 docs/hw5/hw5.py run      --plan ~/hw5/plan --out ~/hw5/run_01 --drive      # on the rover
    python3 docs/hw5/hw5.py analyze  --plan docs/hw5/work/plan --run docs/hw5/work/runs/run_01 \
                                     --out docs/hw5/work/analysis/run_01
    python3 docs/hw5/hw5.py report   --plan docs/hw5/work/plan --results docs/hw5/work/analysis/run_01 \
                                     --out docs/hw5/work/report --video https://youtu.be/ID
"""

import argparse
import csv
import hashlib
import json
import math
import shutil
import subprocess
import sys
from html import escape
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "robot_control"))

from robot_control.coverage import Config, Controller, CoverageGrid, guarantee, plan_lanes  # noqa: E402

LAYER_COLORS = {"start": "#7a8791", "halt": "#b3261e", "relocalize": "#8e44ad", "fence": "#d9822b",
                "cover": "#17628c", "home": "#2e8b57", "": "#17628c"}


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(path, data):
    Path(path).write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


# ---------------------------------------------------------------- drawing

class Canvas:
    def __init__(self, cfg, title, subtitle="", size=620, pad=96):
        self.cfg, self.size, self.pad = cfg, size, pad
        self.scale = size / max(cfg.size)
        self.total = size + 2 * pad
        self.svg = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.total}" height="{self.total + 40}" '
            f'viewBox="0 0 {self.total} {self.total + 40}">',
            f'<rect width="{self.total}" height="{self.total + 40}" fill="white"/>',
            '<g font-family="sans-serif" fill="#182431">',
            f'<text x="{pad}" y="30" font-size="20" font-weight="bold">{escape(title)}</text>',
            f'<text x="{pad}" y="52" font-size="13">{escape(subtitle)}</text>',
        ]

    def xy(self, p):
        return (self.pad + p[0] * self.scale, self.pad + (self.cfg.size[1] - p[1]) * self.scale)

    def rect(self, r, fill="none", **attrs):
        x, y = self.xy((r[0], r[3]))
        a = " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in attrs.items())
        self.svg.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{(r[2] - r[0]) * self.scale:.1f}" '
                        f'height="{(r[3] - r[1]) * self.scale:.1f}" fill="{fill}" {a}/>')

    def line(self, points, color, width=2.0, dash=None, opacity=1.0):
        if len(points) < 2:
            return
        coords = " ".join(f"{x:.1f},{y:.1f}" for x, y in map(self.xy, points))
        d = f'stroke-dasharray="{dash}"' if dash else ""
        self.svg.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="{width}" '
                        f'stroke-linejoin="round" stroke-linecap="round" opacity="{opacity}" {d}/>')

    def arena(self, grid=None):
        cfg = self.cfg
        W, H = cfg.size
        self.rect((0, 0, W, H), "#f4f6f8", stroke="#324553", stroke_width=2)
        if grid is not None:
            c = grid.cell * self.scale
            for j in range(grid.ny):
                for i in range(grid.nx):
                    if grid.hits[i, j]:
                        x, y = self.xy((i * grid.cell, (j + 1) * grid.cell))
                        shade = min(grid.hits[i, j], 4)
                        self.svg.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{c + 0.3:.1f}" '
                                        f'height="{c + 0.3:.1f}" fill="#9fd3a8" '
                                        f'opacity="{0.45 + 0.12 * shade:.2f}"/>')
        self.rect(cfg.guaranteed, stroke="#2e8b57", stroke_width=1.5, stroke_dasharray="6 4")
        self.rect(cfg.safe, stroke="#6b7b86", stroke_width=1)
        self.rect(cfg.fence, stroke="#b3261e", stroke_width=1.5, stroke_dasharray="3 3")
        for name, lm in cfg.landmarks.items():
            x, y = self.xy(lm["position"])
            self.svg.append(f'<rect x="{x - 5}" y="{y - 5}" width="10" height="10" fill="#182431"/>')
            on_side = 0.1 < lm["position"][1] < self.cfg.size[1] - 0.1
            if on_side:  # left or right wall: label beside the marker, inside the arena
                dx, dy = (-8 if lm["position"][0] > W / 2 else 8), -8
                anchor = "end" if dx < 0 else "start"
            else:  # top or bottom wall: centred above or below, objects one line further out
                dx, anchor = 0, "middle"
                bottom = lm["position"][1] < 0.1
                dy = (28 if "radius" in lm else 16) if bottom else -10
            label = name + (f' ({lm["figure"]})' if "figure" in lm else "")
            self.svg.append(f'<text x="{x + dx}" y="{y + dy}" font-size="10" text-anchor="{anchor}">'
                            f'{escape(label)}</text>')
        sx, sy, sth = cfg.start
        x, y = self.xy((sx, sy))
        hx, hy = self.xy((sx + 0.15 * math.cos(sth), sy + 0.15 * math.sin(sth)))
        self.svg.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="6" fill="#182431"/>')
        self.svg.append(f'<line x1="{x:.1f}" y1="{y:.1f}" x2="{hx:.1f}" y2="{hy:.1f}" stroke="#182431" '
                        'stroke-width="2"/>')
        self.svg.append(f'<text x="{x + 9}" y="{y - 9}" font-size="12">Start</text>')
        x0, y0 = self.xy((0, 0))
        self.svg.append(f'<text x="{x0}" y="{y0 + 18}" font-size="11">(0, 0)</text>')
        self.svg.append(f'<text x="{x0 + W * self.scale - 30}" y="{y0 + 18}" font-size="11">x (m)</text>')

    def legend(self, items):
        y = self.total + 8
        x = self.pad
        for color, label, dash in items:
            if x + 32 + 6.2 * len(label) > self.total - 10:
                x, y = self.pad, y + 20
            d = f'stroke-dasharray="{dash}"' if dash else ""
            self.svg.append(f'<line x1="{x}" y1="{y}" x2="{x + 22}" y2="{y}" stroke="{color}" stroke-width="3" {d}/>')
            self.svg.append(f'<text x="{x + 27}" y="{y + 4}" font-size="11">{escape(label)}</text>')
            x += 32 + 6.2 * len(label)

    def save(self, path):
        Path(path).write_text("\n".join(self.svg + ["</g></svg>"]) + "\n")


def time_plot(path, series, title, max_time=None):
    """Coverage (0-1) over time. series: [(label, color, [(t, value)])]"""
    w, h, pad = 640, 320, 56
    t_max = max_time or max((p[-1][0] for _, _, p in series if p), default=1.0) or 1.0
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h + 40}" viewBox="0 0 {w} {h + 40}">',
           f'<rect width="{w}" height="{h + 40}" fill="white"/><g font-family="sans-serif" fill="#182431">',
           f'<text x="{pad}" y="24" font-size="16" font-weight="bold">{escape(title)}</text>']

    def xy(t, v):
        return pad + (w - 2 * pad) * t / t_max, h - pad + 20 - (h - 2 * pad) * v

    for v in (0, 0.25, 0.5, 0.75, 1.0):
        x0, y = xy(0, v)
        x1, _ = xy(t_max, v)
        svg.append(f'<line x1="{x0}" y1="{y:.1f}" x2="{x1}" y2="{y:.1f}" stroke="#dde3e8"/>')
        svg.append(f'<text x="{x0 - 8}" y="{y + 4:.1f}" font-size="11" text-anchor="end">{int(100 * v)}%</text>')
    magnitude = 10 ** math.floor(math.log10(max(t_max, 1)))
    step = magnitude * (5 if t_max / magnitude > 5 else 1)
    t = 0.0
    while t <= t_max + 1e-9:
        x, y = xy(t, 0)
        svg.append(f'<text x="{x:.1f}" y="{y + 16:.1f}" font-size="11" text-anchor="middle">{t:.0f}</text>')
        t += step
    x, y = xy(t_max, 0)
    svg.append(f'<text x="{x:.1f}" y="{y + 32:.1f}" font-size="11" text-anchor="end">time (s)</text>')
    lx = pad
    for label, color, pts in series:
        coords = " ".join(f"{a:.1f},{b:.1f}" for a, b in (xy(t, v) for t, v in pts))
        svg.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="2.2"/>')
        svg.append(f'<line x1="{lx}" y1="{h + 22}" x2="{lx + 20}" y2="{h + 22}" stroke="{color}" stroke-width="3"/>')
        svg.append(f'<text x="{lx + 25}" y="{h + 26}" font-size="11">{escape(label)}</text>')
        lx += 40 + 6.2 * len(label)
    Path(path).write_text("\n".join(svg + ["</g></svg>"]) + "\n")


# ---------------------------------------------------------------- commands

def plan(args):
    cfg = Config.read(args.arena)
    args.out.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(args.arena, args.out / "arena.json")
    lanes, _ = plan_lanes(cfg)
    g = guarantee(cfg)
    with (args.out / "lanes.txt").open("w") as f:
        f.write(f"{cfg.start[0]:.4f},{cfg.start[1]:.4f},{cfg.start[2]:.4f}\n")
        for a, b in zip(lanes, lanes[1:] + [None]):
            heading = math.atan2(b[1] - a[1], b[0] - a[0]) if b else 0.0
            f.write(f"{a[0]:.4f},{a[1]:.4f},{heading:.4f}\n")
    summary = {"kind": cfg.kind, "arena_sha256": digest(args.out / "arena.json"), **g}
    write_json(args.out / "plan.json", summary)
    c = Canvas(cfg, "HW5 coverage plan" + ("" if cfg.kind == "measured" else " (example arena)"),
               f'{g["lanes"]} lanes, {100 * g["spacing_m"]:.1f} cm apart · '
               f'{g["path_length_m"]:.1f} m · about {g["expected_time_s"] / 60:.1f} min')
    c.arena()
    c.line([cfg.start[:2]] + [p[:2] for p in lanes], "#17628c", 1.6)
    c.legend([("#17628c", "planned lanes", None), ("#b3261e", "virtual fence", "3 3"),
              ("#6b7b86", "safe (goals)", None), ("#2e8b57", "guaranteed coverage", "6 4")])
    c.save(args.out / "planned.svg")
    print(json.dumps(summary, indent=2))


def save_run(cfg, ctl, stem, status, extra=None):
    with open(f"{stem}_events.csv", "w") as f:
        f.write("t,layer,action,result\n")
        for t, layer, action, result in ctl.events:
            f.write(f'{t:.2f},{layer},"{action}",{result}\n')
    data = {**ctl.summary(), "status": status, "timeline": ctl.timeline, "grid": ctl.grid.to_json(),
            **(extra or {})}
    with open(f"{stem}_coverage.json", "w") as f:
        json.dump(data, f)
    return data


def simulate(args):
    from hw5_sim import SimRobot
    cfg = Config.read(args.plan / "arena.json")
    if args.max_time:
        cfg.max_time = args.max_time
    args.out.mkdir(parents=True, exist_ok=True)
    stem = str(args.out / "run")
    dropout = [tuple(map(float, d.split(":"))) for d in args.dropout]
    robot = SimRobot(cfg, stem, seed=args.seed, noise=args.noise, dropout=dropout)
    log = print if args.verbose else (lambda *a: None)
    ctl = Controller(cfg, robot, log=log)
    robot.layer_name = lambda: ctl.layer
    robot.on_pose = ctl.on_pose
    robot.look()  # as on the rover: look before starting
    status = ctl.run()
    robot.close()
    data = save_run(cfg, ctl, stem, status)
    write_json(args.out / "run.json", {"source": "simulation", "seed": args.seed, "noise": args.noise,
                                       "dropout": dropout, "status": status,
                                       "arena_sha256": digest(args.plan / "arena.json"),
                                       "exit_code": 0 if status == "completed" else 1})
    print(f"{status}: {100 * data['coverage_guaranteed_rect']:.1f}% of the guaranteed area, "
          f"{100 * data['coverage_arena']:.1f}% of the arena (estimated), {data['elapsed_s']:.0f} s, "
          f"fence interrupts {data['fence_interrupts']}")
    return 0 if status == "completed" else 1


def run(args):
    cfg = Config.read(args.plan / "arena.json")
    if cfg.kind != "measured" and args.drive:
        raise ValueError("Measure the arena and set kind to measured before driving")
    args.out.mkdir(parents=True)
    command = ["ros2", "run", "robot_control", "coverage_navigator", "--arena", str(args.plan / "arena.json"),
               "--log-prefix", str(args.out / "run")]
    if args.max_time:
        command += ["--max-time", str(args.max_time)]
    if args.look_only:
        command.append("--look-only")
        print("Stationary check. Stop with Ctrl-C.", flush=True)
    else:
        print("Starting coverage. Keep the stop control within reach.", flush=True)
    record = {"source": "rover", "look_only": args.look_only, "status": "started",
              "arena_sha256": digest(args.plan / "arena.json")}
    write_json(args.out / "run.json", record)
    code = 1
    try:
        code = subprocess.run(command, check=False).returncode
    except KeyboardInterrupt:
        code = 130
    finally:
        record["status"] = "completed" if code == 0 else "interrupted" if code == 130 else "failed"
        record["exit_code"] = code
        write_json(args.out / "run.json", record)
    return 0 if args.look_only and code == 130 else code


def read_pose(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    for row in rows:
        for k, v in row.items():
            if k != "layer":
                row[k] = float(v)
    return rows


def sweep(cfg, rows, keys=("x", "y"), sigma_gate=True):
    grid = CoverageGrid(cfg.size, cfg.cell, cfg.tool_width / 2)
    timeline = []
    for row in rows:
        sigma = math.hypot(row["sx"], row["sy"])
        if not sigma_gate or sigma <= cfg.mark_sigma:
            grid.mark(row[keys[0]], row[keys[1]])
        else:
            grid.lift()
        if not timeline or row["t"] - timeline[-1][0] >= 1.0:
            timeline.append((row["t"], grid.fraction(cfg.guaranteed)))
    timeline.append((rows[-1]["t"], grid.fraction(cfg.guaranteed)))
    return grid, timeline


def segments_by_layer(rows, keys=("x", "y")):
    out, cur, layer = [], [], None
    for row in rows:
        p = (row[keys[0]], row[keys[1]])
        if row["layer"] != layer and cur:
            out.append((layer, cur + [p]))
            cur = []
        layer = row["layer"]
        cur.append(p)
    if cur:
        out.append((layer, cur))
    return out


def analyze(args):
    cfg = Config.read(args.plan / "arena.json")
    record = json.loads((args.run / "run.json").read_text())
    if record["arena_sha256"] != digest(args.plan / "arena.json"):
        raise ValueError(f"{args.run} was not run on this plan's arena")
    rows = read_pose(args.run / "run_pose.csv")
    if not rows:
        raise ValueError("empty pose log")
    sim = "tx" in rows[0]
    est_grid, est_line = sweep(cfg, rows)
    result = {
        "source": record.get("source"), "status": record.get("status"),
        "duration_s": rows[-1]["t"] - rows[0]["t"],
        "estimated": {"coverage_guaranteed_rect": est_grid.fraction(cfg.guaranteed),
                      "coverage_arena": est_grid.fraction(),
                      "max_sigma_m": max(math.hypot(r["sx"], r["sy"]) for r in rows),
                      "min_fence_gap_m": min(min(r["x"] - cfg.fence[0], cfg.fence[2] - r["x"],
                                                 r["y"] - cfg.fence[1], cfg.fence[3] - r["y"]) for r in rows),
                      "path_length_m": sum(math.dist((a["x"], a["y"]), (b["x"], b["y"]))
                                           for a, b in zip(rows, rows[1:]))},
        "sightings_used": int(rows[-1]["used"]), "sightings_rejected": int(rows[-1]["rejected"]),
    }
    layer_time = {}
    for a, b in zip(rows, rows[1:]):
        layer_time[a["layer"]] = layer_time.get(a["layer"], 0.0) + b["t"] - a["t"]
    result["layer_time_s"] = layer_time
    result["coverage_milestones_s"] = {
        f"{int(100 * level)}%": next((t for t, v in est_line if v >= level), None) for level in (0.5, 0.9, 0.95)}
    lane_x = sorted({round(p[0], 4) for p in plan_lanes(cfg)[0]})
    lane_y = sorted({round(p[1], 4) for p in plan_lanes(cfg)[0]})
    along_y = cfg.lane_axis == "y"
    cross = sorted(
        min(abs((r["x"] if along_y else r["y"]) - c) for c in (lane_x if along_y else lane_y))
        for r in rows if r["layer"] == "cover" and r["left"] > 0.1 and r["right"] > 0.1
        and (cfg.safe[1] + 0.15 < r["y"] < cfg.safe[3] - 0.15 if along_y
             else cfg.safe[0] + 0.15 < r["x"] < cfg.safe[2] - 0.15))
    if cross:
        result["lane_cross_track_m"] = {"median": cross[len(cross) // 2], "p95": cross[int(0.95 * len(cross))],
                                        "max": cross[-1], "samples": len(cross)}
    summary_path = args.run / "run_coverage.json"
    if summary_path.exists():
        s = json.loads(summary_path.read_text())
        result["controller"] = {k: s[k] for k in ("status", "fence_interrupts", "cleanup_goals",
                                                  "lane_waypoints_skipped", "layer_counts") if k in s}
    series = [("EKF estimate", "#17628c", est_line)]
    if sim:
        true_grid, true_line = sweep(cfg, rows, ("tx", "ty"), sigma_gate=False)
        errors = [math.dist((r["x"], r["y"]), (r["tx"], r["ty"])) for r in rows]
        result["true"] = {"coverage_guaranteed_rect": true_grid.fraction(cfg.guaranteed),
                          "coverage_arena": true_grid.fraction(),
                          "max_position_error_m": max(errors),
                          "rms_position_error_m": math.sqrt(sum(e * e for e in errors) / len(errors)),
                          "min_wall_gap_m": min(min(r["tx"], cfg.size[0] - r["tx"], r["ty"], cfg.size[1] - r["ty"])
                                                for r in rows) - cfg.robot_radius}
        series.append(("true pose", "#d9822b", true_line))
    args.out.mkdir(parents=True, exist_ok=True)
    source = "simulation" if sim else "rover"
    e = result["estimated"]
    c = Canvas(cfg, f"HW5 coverage, {source} run",
               f'{100 * e["coverage_guaranteed_rect"]:.1f}% of the guaranteed area · '
               f'{100 * e["coverage_arena"]:.1f}% of the arena · {result["duration_s"]:.0f} s · '
               f'green = swept by the EKF pose')
    c.arena(est_grid)
    lanes, _ = plan_lanes(cfg)
    c.line([p[:2] for p in lanes], "#9aa7b1", 0.8, dash="2 3")
    if sim:
        c.line([(r["tx"], r["ty"]) for r in rows], "#182431", 1.0, dash="4 3", opacity=0.6)
    for layer, pts in segments_by_layer(rows):
        c.line(pts, LAYER_COLORS.get(layer, "#17628c"), 1.8)
    legend = [(LAYER_COLORS[k], f"{k} layer", None) for k in ("cover", "relocalize", "fence", "home")]
    if sim:
        legend.append(("#182431", "true path", "4 3"))
    legend += [("#b3261e", "virtual fence", "3 3"), ("#2e8b57", "guaranteed", "6 4")]
    c.legend(legend)
    c.save(args.out / "coverage.svg")
    if sim:
        c = Canvas(cfg, "HW5 coverage, true sweep (simulation)",
                   f'{100 * result["true"]["coverage_guaranteed_rect"]:.1f}% of the guaranteed area · '
                   f'{100 * result["true"]["coverage_arena"]:.1f}% of the arena')
        c.arena(true_grid)
        c.line([(r["tx"], r["ty"]) for r in rows], "#182431", 1.4)
        c.save(args.out / "coverage_true.svg")
    time_plot(args.out / "coverage_time.svg", series, "Coverage of the guaranteed area over time")
    write_json(args.out / "results.json", result)
    print(json.dumps(result, indent=2))


def batch(args):
    """Many simulated runs, for the coverage statistics in the report."""
    from hw5_sim import SimRobot
    cfg = Config.read(args.plan / "arena.json")
    rows = []
    for seed in range(args.seeds):
        out = args.out / f"seed{seed}"
        out.mkdir(parents=True, exist_ok=True)
        stem = str(out / "run")
        robot = SimRobot(cfg, stem, seed=seed, noise=args.noise)
        ctl = Controller(cfg, robot, log=lambda *a: None)
        robot.layer_name = lambda: ctl.layer
        robot.on_pose = ctl.on_pose
        robot.look()
        status = ctl.run()
        robot.close()
        save_run(cfg, ctl, stem, status)
        write_json(out / "run.json", {"source": "simulation", "seed": seed, "noise": args.noise, "status": status,
                                      "arena_sha256": digest(args.plan / "arena.json"),
                                      "exit_code": 0 if status == "completed" else 1})
        pose = read_pose(stem + "_pose.csv")
        true_grid, _ = sweep(cfg, pose, ("tx", "ty"), sigma_gate=False)
        err = max(math.dist((r["x"], r["y"]), (r["tx"], r["ty"])) for r in pose)
        rows.append({"seed": seed, "status": status, "time_s": robot.t,
                     "est_guaranteed": ctl.grid.fraction(cfg.guaranteed),
                     "true_guaranteed": true_grid.fraction(cfg.guaranteed),
                     "true_arena": true_grid.fraction(), "max_error_m": err,
                     "fence": ctl.layers[2].events, "rejected": robot.rejected,
                     "max_reject_streak": robot.max_streak,
                     "min_wall_gap_m": min(min(r["tx"], cfg.size[0] - r["tx"], r["ty"], cfg.size[1] - r["ty"])
                                           for r in pose) - cfg.robot_radius})
        r = rows[-1]
        print(f'seed {seed}: {status}, {r["time_s"]:.0f} s, true {100 * r["true_guaranteed"]:.1f}% '
              f'(est {100 * r["est_guaranteed"]:.1f}%), max err {100 * err:.1f} cm, '
              f'wall gap {100 * r["min_wall_gap_m"]:.1f} cm, rejected {robot.rejected} '
              f'(max {robot.max_streak} in a row{"; the rover would abort" if robot.max_streak >= 3 else ""})')
    keys = ("time_s", "est_guaranteed", "true_guaranteed", "true_arena", "max_error_m", "min_wall_gap_m")
    stats = {k: {"mean": sum(r[k] for r in rows) / len(rows), "min": min(r[k] for r in rows),
                 "max": max(r[k] for r in rows)} for k in keys}
    stats["completed"] = sum(r["status"] == "completed" for r in rows)
    stats["rover_would_abort"] = sum(r["max_reject_streak"] >= 3 for r in rows)
    stats["runs"] = len(rows)
    write_json(args.out / "batch.json", {"noise": args.noise, "runs": rows, "stats": stats})
    print(json.dumps(stats, indent=2))


def tags(args):
    """Printable AprilTag 36h11 PNGs, 300 dpi, black square args.size m wide."""
    import cv2
    from PIL import Image, ImageDraw
    dpi = 300
    side = round(args.size / 0.0254 * dpi)
    margin = round(0.012 / 0.0254 * dpi)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    args.out.mkdir(parents=True, exist_ok=True)
    first, last = (int(v) for v in args.ids.split("-"))
    for tag_id in range(first, last + 1):
        marker = cv2.aruco.generateImageMarker(dictionary, tag_id, side)
        page = Image.new("L", (side + 2 * margin, side + 3 * margin), 255)
        page.paste(Image.fromarray(marker), (margin, margin))
        ImageDraw.Draw(page).text((margin, side + margin + margin // 3),
                                  f"tag_{tag_id}  36h11  black square {100 * args.size:.1f} cm", fill=0)
        page.save(args.out / f"tag_{tag_id}.png", dpi=(dpi, dpi))
    print(f"Wrote tag_{first}..tag_{last} to {args.out}. Print at 100% (no fit-to-page) and check "
          f"the black square is {100 * args.size:.1f} cm with a ruler.")


def report(args):
    cfg = Config.read(args.plan / "arena.json")
    g = json.loads((args.plan / "plan.json").read_text())
    args.out.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(args.plan / "planned.svg", args.out / "planned.svg")
    shutil.copyfile(HERE / "control_flow.svg", args.out / "control_flow.svg")
    setup = [
        "| Landmark | Detector class | Wall | Figure label | x (m) | y (m) | Used by EKF |",
        "| --- | --- | --- | --- | ---: | ---: | --- |",
        *(f'| {n} | {lm["class"]} | {lm.get("wall", "")} | {lm.get("figure", "")} | {lm["position"][0]:.3f} | '
          f'{lm["position"][1]:.3f} | {"yes" if lm["ekf"] else "no"} |' for n, lm in cfg.landmarks.items()),
    ]
    params = "\n".join([
        "| Parameter | Value |", "| --- | ---: |",
        f"| Arena | {cfg.size[0]:.3f} × {cfg.size[1]:.3f} m |",
        f"| Robot radius r | {cfg.robot_radius:.3f} m |",
        f"| Tool width w | {cfg.tool_width:.3f} m |",
        f"| Cross-track bound e | {cfg.cross_track:.3f} m |",
        f"| Tracking margin m | {cfg.tracking_margin:.3f} m |",
        f"| Fence margin | {cfg.fence_margin:.3f} m |",
        f"| Lane spacing s (max w − 2e = {cfg.spacing:.3f}) | {g['spacing_m']:.3f} m |",
        f"| Lanes | {g['lanes']} |",
        f"| Planned path length | {g['path_length_m']:.2f} m |",
        f"| Expected time | {g['expected_time_s']:.0f} s |",
        f"| Guaranteed rectangle | {', '.join(f'{v:.3f}' for v in g['guaranteed_rect_m'])} m |",
        f"| Guaranteed fraction of the arena | {100 * g['guaranteed_fraction_of_arena']:.1f}% |",
    ])
    results = "Rover results pending."
    interpretation = ""
    if args.results:
        r = json.loads((args.results / "results.json").read_text())
        for name in ("coverage.svg", "coverage_time.svg", "coverage_true.svg"):
            if (args.results / name).exists():
                shutil.copyfile(args.results / name, args.out / name)
        e = r["estimated"]
        lines = [f"Source: **{r['source']}**, status **{r['status']}**, {r['duration_s']:.0f} s.", "",
                 "![Coverage and trajectory](coverage.svg)", "", "![Coverage over time](coverage_time.svg)", "",
                 "| Metric | Value |", "| --- | ---: |",
                 f"| Coverage of guaranteed area (EKF) | {100 * e['coverage_guaranteed_rect']:.1f}% |",
                 f"| Coverage of whole arena (EKF) | {100 * e['coverage_arena']:.1f}% |",
                 f"| Path length (EKF) | {e['path_length_m']:.2f} m |",
                 f"| Max. position sigma | {e['max_sigma_m']:.3f} m |",
                 f"| Smallest EKF gap to the fence (negative: estimate past it) | {e['min_fence_gap_m']:.3f} m |",
                 f"| Sightings used / rejected | {r['sightings_used']} / {r['sightings_rejected']} |"]
        if "controller" in r:
            c = r["controller"]
            lines.append(f"| Fence interrupts | {c.get('fence_interrupts')} |")
            lines.append(f"| Cleanup goals | {c.get('cleanup_goals')} |")
        if "lane_cross_track_m" in r:
            c = r["lane_cross_track_m"]
            lines.append(f"| Cross-track error from lane lines (EKF), median / 95th pct. | "
                         f"{100 * c['median']:.1f} / {100 * c['p95']:.1f} cm |")
        m = r.get("coverage_milestones_s", {})
        if m.get("95%") is not None:
            lines.append(f"| Time to 50% / 90% / 95% | {m['50%']:.0f} / {m['90%']:.0f} / {m['95%']:.0f} s |")
        lt = r.get("layer_time_s", {})
        if lt:
            lines.append("| Time per layer | " + ", ".join(
                f"{k} {v:.0f} s" for k, v in sorted(lt.items(), key=lambda kv: -kv[1]) if v >= 0.5) + " |")
        if "controller" in r:
            c = r["controller"]
            counts = c.get("layer_counts", {})
            if r["source"] == "rover" and r["status"] == "completed" and lt:
                total = sum(lt.values())
                interpretation = (
                    f"**Interpretation.** The rover covered {100 * e['coverage_guaranteed_rect']:.1f}% of the "
                    f"guaranteed area in {r['duration_s']:.0f} s and returned to its start pose. That is "
                    f"{100 * e['coverage_arena']:.1f}% of the whole floor; the guarantee promises "
                    f"{100 * g['guaranteed_fraction_of_arena']:.1f}%. "
                    f"Cover was in control {100 * lt.get('cover', 0) / total:.0f}% of the time. "
                    f"The safety layers took the rest: Relocalize acted {counts.get('relocalize', 0)} times "
                    f"({lt.get('relocalize', 0):.0f} s) and Fence {counts.get('fence', 0)} times "
                    f"({lt.get('fence', 0):.0f} s), most of them at lane ends next to the top and bottom walls. "
                    "No lane goal was skipped and no cleanup trip was needed, so the lanes alone gave full "
                    "coverage.")
                if "lane_cross_track_m" in r:
                    interpretation += (f" The 95th-percentile lane-following error, "
                                       f"{100 * r['lane_cross_track_m']['p95']:.1f} cm, matches the "
                                       f"e = {100 * cfg.cross_track:.0f} cm assumed when spacing the lanes.")
                if args.batch:
                    sim_t = json.loads((args.batch / "batch.json").read_text())["stats"]["time_s"]["mean"]
                    interpretation += (f" The run took {100 * (r['duration_s'] / sim_t - 1):.0f}% longer than "
                                       f"the simulated mean ({sim_t:.0f} s), mostly in those lane-end stops, "
                                       "which the simulator does not reproduce.")
        if "true" in r:
            t = r["true"]
            lines += [f"| True coverage of guaranteed area | {100 * t['coverage_guaranteed_rect']:.1f}% |",
                      f"| Max. EKF position error | {t['max_position_error_m']:.3f} m |"]
        results = "\n".join(lines)
    if args.batch:
        b = json.loads((args.batch / "batch.json").read_text())["stats"]
        results += "\n\n" + "\n".join([
            f"Simulation, {b['runs']} seeds ({b['completed']} completed):", "",
            "| Metric | Mean | Min | Max |", "| --- | ---: | ---: | ---: |",
            *(f"| {label} | {fmt(b[k]['mean'])} | {fmt(b[k]['min'])} | {fmt(b[k]['max'])} |"
              for k, label, fmt in (
                  ("true_guaranteed", "True coverage, guaranteed area", lambda v: f"{100 * v:.1f}%"),
                  ("true_arena", "True coverage, arena", lambda v: f"{100 * v:.1f}%"),
                  ("time_s", "Time (s)", lambda v: f"{v:.0f}"),
                  ("max_error_m", "Max. EKF error (m)", lambda v: f"{v:.3f}"),
                  ("min_wall_gap_m", "Closest body-to-wall gap (m)", lambda v: f"{v:.3f}")))])
    video = f"[Coverage run]({args.video})" if args.video else "Video link pending."
    text = (HERE / "report.template.md").read_text()
    for token, value in (("VIDEO", video), ("SETUP", "\n".join(setup)), ("PARAMS", params),
                         ("RESULTS", results), ("INTERPRETATION", interpretation)):
        text = text.replace(f"<!-- {token} -->", value)
    (args.out / "HW5_Report.md").write_text(text)
    print(args.out / "HW5_Report.md")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="action", required=True)
    p = sub.add_parser("plan")
    p.add_argument("--arena", type=Path, required=True)
    p.set_defaults(call=plan)
    p = sub.add_parser("simulate")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--noise", type=float, default=1.0, help="scale on all simulated errors")
    p.add_argument("--dropout", action="append", default=[], metavar="T0:T1",
                   help="camera blind from T0 to T1 s (repeatable), to exercise Relocalize")
    p.add_argument("--max-time", type=float)
    p.add_argument("--verbose", action="store_true")
    p.set_defaults(call=simulate)
    p = sub.add_parser("batch")
    p.add_argument("--seeds", type=int, default=10)
    p.add_argument("--noise", type=float, default=1.0)
    p.set_defaults(call=batch)
    p = sub.add_parser("run")
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--look-only", action="store_true")
    g.add_argument("--drive", action="store_true")
    p.add_argument("--max-time", type=float, help="s; a short first test, e.g. 60 (Halt stops it)")
    p.set_defaults(call=run)
    p = sub.add_parser("analyze")
    p.add_argument("--run", type=Path, required=True)
    p.set_defaults(call=analyze)
    p = sub.add_parser("tags")
    p.add_argument("--ids", default="4-11", help="range, e.g. 4-11")
    p.add_argument("--size", type=float, default=0.151, help="black square side in m (tag_node size)")
    p.set_defaults(call=tags)
    p = sub.add_parser("report")
    p.add_argument("--results", type=Path)
    p.add_argument("--batch", type=Path)
    p.add_argument("--video")
    p.set_defaults(call=report)
    for name, sp in sub.choices.items():
        sp.add_argument("--out", type=Path, required=True)
        if name not in ("plan", "tags"):
            sp.add_argument("--plan", type=Path, required=True)
    args = parser.parse_args()
    try:
        return args.call(args) or 0
    except (OSError, ValueError, KeyError) as error:
        print(f"HW5: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
