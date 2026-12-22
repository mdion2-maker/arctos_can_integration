#!/usr/bin/env python3
"""Draw on the paper with the pen in the gripper (arm_safety.PEN_LENGTH_M).

    python3 draw.py line X1 Y1 X2 Y2          # one straight stroke (inches, base frame)
    python3 draw.py poly X1 Y1 X2 Y2 X3 Y3 ...  # one continuous pen-down polyline
    python3 draw.py shape rect|star|circle|heart CX CY [--size 2]
    python3 draw.py text "MERRY" X_BASE [--height 1] [--cy 0]   # stroke letters, reading +y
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
PRESS = 1 / 32                              # in, into the paper (1/16 too firm, 0 skipped)
HOVER = 0.25                                # in, above the paper between strokes
STEP = 5.0                                  # mm per piece along a stroke
# Paper height: touch-offs on the taped-down cardboard, 2026-12-22 pm, pen 4.25 in,
# 1/32-1/16 steps. The cardboard is not flat (dips near x -18.5, drops toward the base).
PAPER_POINTS = [  # (x, y, z) in
    (-20.0, 0.0, -1.4375),
    (-18.5, -2.0, -1.5625), (-18.5, 0.0, -1.5625), (-18.5, 2.0, -1.53125),
    (-16.5, -3.0, -1.5), (-16.5, 0.0, -1.5625), (-16.5, 3.0, -1.46875),
    (-15.0, 0.0, -1.6875), (-14.3, 0.0, -1.7175),
]


def paper_z(x, y):
    """Inverse-distance-weighted height: exact at each touch-off, never beyond the
    highest or lowest one (no runaway extrapolation)."""
    num = den = 0.0
    for px, py, pz in PAPER_POINTS:
        d2 = (x - px) ** 2 + (y - py) ** 2
        if d2 < 1e-8:
            return pz
        w = 1.0 / d2
        num += w * pz
        den += w
    return num / den


def on_paper(points):
    """Heights given relative to PAPER_Z become relative to the measured paper plane."""
    return [(x, y, z - PAPER_Z + paper_z(x, y)) for x, y, z in points]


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
    return overlap(pts + [pts[0]])


OVERLAP = 0.25                              # in, closed shapes carry on past their start


def overlap(path, d=OVERLAP):
    """Closed path: carry on along its first segments for d inches, so a lagging tip
    still meets the start (owner 2026-12-22: gap at the start corner)."""
    out = list(path)
    for a, b in zip(path[:-1], path[1:]):
        seg = math.dist(a, b)
        if seg >= d:
            out.append((a[0] + (b[0] - a[0]) * d / seg, a[1] + (b[1] - a[1]) * d / seg))
            break
        out.append(b)
        d -= seg
    return out


# Stroke font: unit height, (u right, v up); each letter a list of polylines.
def _arc(cu, cv, ru, rv, a0, a1, n=10):
    return [(cu + ru * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
             cv + rv * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]


FONT = {
    "M": (0.7, [[(0, 0), (0, 1), (0.35, 0.45), (0.7, 1), (0.7, 0)]]),
    "E": (0.6, [[(0.6, 1), (0, 1), (0, 0), (0.6, 0)], [(0, 0.5), (0.45, 0.5)]]),
    "R": (0.6, [[(0, 0), (0, 1), (0.42, 1)] + _arc(0.42, 0.75, 0.18, 0.25, 90, -90, 6)[1:] + [(0, 0.5)],
                [(0.3, 0.5), (0.6, 0)]]),
    "Y": (0.6, [[(0, 1), (0.3, 0.5), (0.6, 1)], [(0.3, 0.5), (0.3, 0)]]),
    "C": (0.6, [_arc(0.3, 0.5, 0.3, 0.5, 45, 315, 14)]),
    "H": (0.6, [[(0, 0), (0, 1)], [(0.6, 0), (0.6, 1)], [(0, 0.5), (0.6, 0.5)]]),
    "I": (0.4, [[(0, 1), (0.4, 1)], [(0.2, 1), (0.2, 0)], [(0, 0), (0.4, 0)]]),
    "S": (0.6, [_arc(0.3, 0.75, 0.3, 0.25, 20, 270, 9) + _arc(0.3, 0.25, 0.3, 0.25, 90, -160, 9)[1:]]),
    "T": (0.6, [[(0, 1), (0.6, 1)], [(0.3, 1), (0.3, 0)]]),
    "A": (0.6, [[(0, 0), (0.3, 1), (0.6, 0)], [(0.12, 0.4), (0.48, 0.4)]]),
}
GAP = 0.3                                   # letter spacing, in letter heights


def text_strokes(word, x_base, height, cy):
    """Strokes (inches, x y) for word, baseline at x_base, centred on y cy, reading +y;
    'up' on the page is -x."""
    word = word.upper()
    widths = [FONT[c][0] if c in FONT else 0.6 for c in word]
    total = (sum(widths) + GAP * (len(word) - 1)) * height
    y0, strokes = cy - total / 2, []
    for c, w in zip(word, widths):
        if c not in FONT and c != " ":
            raise SystemExit(f"no letter {c!r} in the font: {''.join(sorted(FONT))}")
        for poly in FONT.get(c, (0, []))[1]:
            strokes.append([(x_base - v * height, y0 + u * height) for u, v in poly])
        y0 += (w + GAP) * height
    return strokes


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
    tx = sub.add_parser("text")
    tx.add_argument("word")
    tx.add_argument("x_base", type=float, help="baseline x (in); letters rise toward -x")
    tx.add_argument("--height", type=float, default=1.0)
    tx.add_argument("--cy", type=float, default=0.0, help="centre y (in)")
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
            strokes = [[(a.x1, a.y1), (a.x2, a.y2)]]
        elif a.cmd == "poly":
            if len(a.xy) < 4 or len(a.xy) % 2:
                sys.exit("poly needs X Y pairs, at least two")
            strokes = [list(zip(a.xy[::2], a.xy[1::2]))]
        elif a.cmd == "text":
            strokes = text_strokes(a.word, a.x_base, a.height, a.cy)
        else:
            strokes = [shape(a.kind, a.cx, a.cy, a.size)]
        # Where the paper sits below PAPER_Z, let the pen reach it (this job's area only).
        xy = [p for st in strokes for p in st] + [tuple(float(v) for v in tip(q0)[:2] / IN)]
        low = min(0.0, min(paper_z(x, y) - PAPER_Z for x, y in xy))
        s.PEN_MARGIN = s.PEN_TOUCH_MARGIN + low * IN
        t = time.time()
        here = tuple(float(v) for v in tip(q0)[:2] / IN)
        q = q0
        plan = []                                   # (label, [joint dicts])
        lift0 = solve_path(m, tip, on_paper([here + (zh,)]), q)
        plan.append(("lift", lift0))
        q = lift0[-1]
        for k, st in enumerate(strokes):
            tag = f"stroke {k + 1}/{len(strokes)}"
            travel = solve_path(m, tip, on_paper(stroke_points(here, st[0], zh)[1:]), q)
            q = travel[-1] if travel else q
            down = solve_path(m, tip, on_paper([(*st[0], zd)]), q)
            pts = []
            for p0, p1 in zip(st[:-1], st[1:]):
                pts += stroke_points(p0, p1, zd)[1:]
            draw = solve_path(m, tip, on_paper(pts), down[-1])
            up = solve_path(m, tip, on_paper([(*st[-1], zh)]), draw[-1])
            plan += [(tag + " travel", travel), (tag + " pen down", down),
                     (tag + " drawing", draw), (tag + " lift", up)]
            q, here = up[-1], st[-1]
        n_draw = sum(len(qs) for lb, qs in plan if lb.endswith("drawing"))
        print(f"planned in {time.time() - t:.1f}s: {len(strokes)} stroke(s), "
              f"{n_draw} drawing pieces of {STEP:.0f} mm", flush=True)
        if a.dry_run:
            print("DRY RUN: nothing moved.")
            return
        t = time.time()
        for label, qs in plan:
            run(bus, qs, label)
        print(f"done in {time.time() - t:.1f}s; tip at "
              + ", ".join(f"{v:.2f}" for v in tip(s.raw_to_q(s.read_all(bus, motion.query))) / IN) + " in")
    except (s.Unsafe, motion.MoveError) as e:
        sys.exit(f"*** STOPPED: {e}")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
