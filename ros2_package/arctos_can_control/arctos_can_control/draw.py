#!/usr/bin/env python3
"""Draw on the paper with the pen in the gripper (arm_safety.PEN_LENGTH_M).

    python3 draw.py line X1 Y1 X2 Y2          # one straight stroke (inches, base frame)
    python3 draw.py poly X1 Y1 X2 Y2 X3 Y3 ...  # one continuous pen-down polyline
    python3 draw.py shape rect|star|circle|heart CX CY [--size 2]
    python3 draw.py --dry-run ...

The pen lifts to HOVER above the paper, travels to the start, comes down to PRESS
into the paper, follows the stroke in STEP pieces (each solved pointing straight
down, seeded from the last), then lifts. Every piece is a motion.move_together
move: all joints together, arm_safety's checks, C-catch recovery. The paper is the
surface, at the arm_safety.SURFACE_BELOW_BASE_M height.
"""
import argparse
import math
import sys
import time

import numpy as np
from scipy.optimize import minimize

import can

import arm_safety as s
import goto_xyz as g
import motion

IN = 0.0254
PAPER_Z = s.SURFACE_BELOW_BASE_M / IN       # -1.75 in
PRESS = 1 / 16                              # in, into the paper (owner: touch + 1/16)
HOVER = 0.25                                # in, above the paper between strokes
STEP = 5.0                                  # mm per piece along a stroke


def local_solve(m, tip, target, q_prev):
    """Pointing-down joint angles near q_prev with the tip at target, or None."""
    lim = s.SOFT_LIMITS
    keys = g.IK_KEYS
    roll = q_prev["roll"]
    bounds = [lim[k] for k in keys]
    v0 = [q_prev[k] for k in keys]
    w = np.array([0.2, 1, 1, 1, 0.5]) * 1e-5

    def f(v):
        q = dict(zip(keys, v), roll=roll)
        return (np.sum((tip(q) - target) ** 2) * 1e4
                + np.sum(w * (np.array(v) - v0) ** 2)
                + 50.0 * (1.0 + tip.pointing(q)[2]))

    r = minimize(f, v0, bounds=bounds, method="L-BFGS-B")
    q = dict(zip(keys, r.x), roll=roll)
    if np.linalg.norm(tip(q) - target) > 0.0005 or tip.down_error_deg(q) > 2.0:
        return None
    probs, _ = m.evaluate(q)
    if probs:
        return None
    return q


def solve_path(m, tip, pts_in, q_seed):
    """pts_in: list of (x, y, z) inches -> list of joint dicts (URDF deg)."""
    out, q = [], q_seed
    for p in pts_in:
        target = np.array(p) * IN
        qn = local_solve(m, tip, target, q)
        if qn is None:
            sol = g.solve(m, tip, target, q, down=True)
            if sol is None:
                raise SystemExit(f"no safe pointing-down pose for ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) in")
            qn = sol[1]
        out.append(qn)
        q = qn
    return out


def stroke_points(a, b, z):
    """Points every STEP mm from a to b (inches, x y), at height z."""
    a, b = np.array(a, float), np.array(b, float)
    n = max(1, int(math.ceil(np.linalg.norm(b - a) * IN * 1000 / STEP)))
    return [(*(a + (b - a) * i / n), z) for i in range(n + 1)]


def shape(kind, cx, cy, size):
    """Closed outline (inches, x y), about `size` across, centred on (cx, cy).
    'Up' on the page is -x (away from the base)."""
    r = size / 2
    if kind == "rect":
        h, w = r * 0.7, r                       # x half-height, y half-width
        pts = [(cx - h, cy - w), (cx - h, cy + w), (cx + h, cy + w), (cx + h, cy - w)]
    elif kind == "star":
        pts = []
        for i in range(10):
            ang = math.pi / 2 + i * math.pi / 5
            rr = r if i % 2 == 0 else r * 0.4
            pts.append((cx - rr * math.sin(ang), cy + rr * math.cos(ang)))
    elif kind == "circle":
        n = max(24, int(2 * math.pi * r * IN * 1000 / STEP))
        pts = [(cx - r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    else:   # heart (classic parametric), point toward +x (down the page)
        n = 60
        pts = []
        for i in range(n):
            t = 2 * math.pi * i / n
            hx = 16 * math.sin(t) ** 3
            hy = 13 * math.cos(t) - 5 * math.cos(2 * t) - 2 * math.cos(3 * t) - math.cos(4 * t)
            pts.append((cx - hy / 17 * r, cy + hx / 17 * r))
    return pts + [pts[0]]


def run(bus, qs, label):
    for i, q in enumerate(qs):
        raw = s.read_all(bus, motion.query)
        d = motion.deltas_for(s.raw_to_q(raw), q)
        motion.move_together(bus, d, verbose=False)
        print(f"\r{label}: {i + 1}/{len(qs)}", end="", flush=True)
    print(flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    ln = sub.add_parser("line")
    for k in ("x1", "y1", "x2", "y2"):
        ln.add_argument(k, type=float)
    pl = sub.add_parser("poly")
    pl.add_argument("xy", type=float, nargs="+")
    sh = sub.add_parser("shape")
    sh.add_argument("kind", choices=["rect", "star", "circle", "heart"])
    sh.add_argument("cx", type=float)
    sh.add_argument("cy", type=float)
    sh.add_argument("--size", type=float, default=2.0, help="overall size (in)")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    s.PEN_MARGIN = s.PEN_TOUCH_MARGIN       # the pen is meant to touch here
    m = s.model()
    tip = g.Tip(m)
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        raw = s.read_all(bus, motion.query)
        why = s.trust_problem(raw)
        if why:
            sys.exit(f"positions not trusted: {why}.\n    {s.REMEDY}")
        q0 = s.raw_to_q(raw)
        zd, zh = PAPER_Z - PRESS, PAPER_Z + HOVER
        if a.cmd == "line":
            path = [(a.x1, a.y1), (a.x2, a.y2)]
        elif a.cmd == "poly":
            if len(a.xy) < 4 or len(a.xy) % 2:
                sys.exit("poly needs X Y pairs, at least two")
            path = list(zip(a.xy[::2], a.xy[1::2]))
        else:
            path = shape(a.kind, a.cx, a.cy, a.size)
        A, B = path[0], path[-1]
        t = time.time()
        up_here = solve_path(m, tip, [tuple(tip(q0) / IN)[:2] + (zh,)], q0)
        travel = solve_path(m, tip, stroke_points(tuple(tip(q0) / IN)[:2], A, zh)[1:], up_here[-1])
        down = solve_path(m, tip, [(*A, zd)], travel[-1] if travel else up_here[-1])
        pts = []
        for p0, p1 in zip(path[:-1], path[1:]):
            pts += stroke_points(p0, p1, zd)[1:]
        draw = solve_path(m, tip, pts, down[-1])
        up = solve_path(m, tip, [(*B, zh)], draw[-1])
        print(f"planned in {time.time() - t:.1f}s: lift, {len(travel)} travel, down, "
              f"{len(draw)} drawing pieces of {STEP:.0f} mm, lift", flush=True)
        if a.dry_run:
            print("DRY RUN: nothing moved.")
            return
        t = time.time()
        run(bus, up_here, "lift")
        run(bus, travel, "travel")
        run(bus, down, "pen down")
        t_draw = time.time()
        run(bus, draw, "drawing")
        print(f"stroke drawn in {time.time() - t_draw:.1f}s")
        run(bus, up, "lift")
        print(f"done in {time.time() - t:.1f}s; tip at "
              + ", ".join(f"{v:.2f}" for v in tip(s.raw_to_q(s.read_all(bus, motion.query))) / IN) + " in")
    except (s.Unsafe, motion.MoveError) as e:
        sys.exit(f"*** STOPPED: {e}")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
