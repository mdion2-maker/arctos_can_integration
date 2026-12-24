#!/usr/bin/env python3
"""Move the gripper's tip to an x, y, z point in the base frame.

    python3 goto_xyz.py 0 15 2                 # inches (default)
    python3 goto_xyz.py 0 381 51 --units mm
    python3 goto_xyz.py 10 0 12 --dry-run      # plan and check only, move nothing
    python3 goto_xyz.py 0 15 4 --down          # gripper pointing straight down, to grab
    python3 goto_xyz.py 0 15 4 --align x       # straight down, fingers side by side along x (or y)

    python3 goto_xyz.py --home                 # back to the zeros, roll as parked

Lift first: if the tip starts lower than 5 in above the table, it goes straight up to
5 in before anything else. A target lower than 5 in is reached from 5 in straight above
it, coming straight down. Over the same spot, it just goes straight up or down.

Base frame (the URDF's base_link): origin on the table under X's axis, +x toward X's
motor, +y to the arm's left seen from behind, +z up. The tip is the far end of the
jaws (the point furthest along +x at the zero pose).

How it works:
  1. Reads the live encoders. arm_safety must trust them (home first, or accept).
  2. Solves joint angles for the tip position (inverse kinematics on the URDF). With
     --down the gripper's pointing axis (the roll axis) must face straight down, to
     within 2 deg; otherwise orientation is free. Among the solutions it picks the
     one needing the least joint travel. Roll keeps its current value.
  3. Moves every joint at once (motion.move_together), speeds scaled so they all
     finish together, if that straight path passes arm_safety's check: soft limits,
     30 mm above the surface, 15 mm between parts. If it does not (or with
     --sequential), splits the motion into single-joint moves and tries a few orders,
     keeping the first in which every move passes.
  4. Shows the plan and asks before moving (--yes skips that). Every move is checked
     again just before it runs, stops on endstops, stalls, lag and soft limits, and
     records the result. Y, Z, A and the wrist end with their coils ON (holding).
     Speed caps: motion.SPEED_CAP.

The tip is placed to within about 2 mm in the model. On the real arm, expect
errors of a few mm to a cm or more: the zeros were set by eye, the URDF is the CAD,
and the encoders are on the motors, so slip goes unseen.
"""
import argparse
import itertools
import math
import os
import subprocess
import sys
import time

import numpy as np
from scipy.optimize import least_squares, minimize

import can

import arm_safety as s
import motion

HERE = os.path.dirname(os.path.abspath(__file__))
UNITS = {"in": 0.0254, "mm": 0.001, "m": 1.0}
IK_KEYS = ["x", "y", "z", "a", "tilt"]
ALL_KEYS = IK_KEYS + ["roll"]
LIFT_CLEAR_M = 5.0 * 0.0254                # above the table: lower starts lift to here first
LIFT_DRIFT_M = 0.1 * 0.0254                # how far the lift may stray sideways
# Extra turn for "fingers along x / y", degrees clockwise seen from above, because the real
# fingers sat that far off the axis (owner, 2026-12-24). Check it again after re-homing the wrist.
FINGER_TURN_CW_DEG = 0.0      # minus = counter-clockwise (+2 and -2 both tried 2026-12-24)
# Planned poses stay this far inside the soft limits. A pose right on a limit passes the plan
# but can be refused as the move starts, a hair over (Z at +37.0, 2026-12-24).
LIMIT_INSET_DEG = 0.5
HOME_ROLL = s.ROLL_OFFSET_DEG - 5.0 * s.ROLL_PER_SCALE_DEG * s.SIGN["roll"]    # where home_all parks the roll
HOLD = {"y", "z", "a", "tilt"}             # gravity-loaded: leave coils on
SPEED = {"x": 10, "y": 20, "z": 10, "a": 10, "tilt": 10}
ORDERS = [
    ["x", "tilt", "roll", "a", "z", "y"],          # turn and shape upright, lower with Y last
    ["y", "z", "tilt", "roll", "a", "x"],          # raise first, then turn
    ["z", "y", "tilt", "roll", "a", "x"],
    ["tilt", "roll", "a", "z", "y", "x"],
    ["x", "y", "z", "tilt", "roll", "a"],
    ["y", "x", "z", "tilt", "roll", "a"],
]


def query(bus, i, op, timeout=0.25):
    while bus.recv(0.0) is not None:
        pass
    bus.send(can.Message(arbitration_id=i, data=[op, (i + op) & 0xFF], is_extended_id=False))
    end = time.time() + timeout
    while time.time() < end:
        r = bus.recv(max(0.0, end - time.time()))
        if r is not None and r.arbitration_id == i and r.data[0] == op and len(r.data) == 8:
            return int.from_bytes(r.data[1:7], "big", signed=True)
    return None


class Tip:
    def __init__(self, m):
        self.m = m
        self.local = m.tool_local      # the pen tip if a pen is set (arm_safety.PEN_LENGTH_M)
        # The way the fingers open and close, in Link_6's frame.
        j = m.by_child["Left_jaw_1"]
        t0 = m.link_tfs({k: 0.0 for k in ALL_KEYS})
        d = (t0[j["parent"]] @ s._tf(j["xyz"], j["rpy"]))[:3, :3] @ np.asarray(j["axis"], float)
        self.jaw_local = t0["Link_6_1"][:3, :3].T @ (d / np.linalg.norm(d))

    def __call__(self, q):
        return (self.m.link_tfs(q)["Link_6_1"] @ self.local)[:3]

    def pointing(self, q):
        """Unit vector the gripper points along: its roll axis, outward."""
        return -(self.m.link_tfs(q)["Link_6_1"][:3, :3] @ np.array([0.0, 1.0, 0.0]))

    def jaw_axis(self, q):
        """Unit vector along the line between the two fingers, base frame."""
        return self.m.link_tfs(q)["Link_6_1"][:3, :3] @ self.jaw_local

    twist_cw = 0.0           # extra clockwise turn from the axis for the next spot, degrees

    def finger_line(self, axis):
        """Where the model's finger line must point for the real one to lie along x or y."""
        a = math.radians((0.0 if axis == "x" else 90.0) - FINGER_TURN_CW_DEG - self.twist_cw)
        return np.array([math.cos(a), math.sin(a), 0.0])

    def align_error_deg(self, q, axis):
        """Angle between the fingers' line and finger_line(axis) (either way round)."""
        return math.degrees(math.acos(min(1.0, abs(self.jaw_axis(q) @ self.finger_line(axis)))))

    def down_error_deg(self, q):
        return math.degrees(math.acos(max(-1.0, min(1.0, -self.pointing(q)[2]))))


def solve(m, tip, target, q0, down=False):
    """Joint angles (URDF deg) putting the tip at target; None if unreachable."""
    lim = s.SOFT_LIMITS
    roll = q0["roll"]
    base = math.degrees(math.atan2(target[1], target[0]))
    xs = sorted({round(v, 1) for k in (-1, 0, 1) for v in (base + 360 * k,)
                 if lim["x"][0] <= v <= lim["x"][1]} | {q0["x"]}, key=lambda v: abs(v - q0["x"]))
    best = None
    for x0 in xs[:3]:
        for y0 in (q0["y"], 20, 60):
            for z0 in (q0["z"], -40, 20):
                for t0 in (q0["tilt"], -30, 15):
                    v0 = [x0, y0, z0, q0["a"], t0]
                    bounds = [(lim[k][0] + LIMIT_INSET_DEG, lim[k][1] - LIMIT_INSET_DEG) for k in IK_KEYS]
                    w = np.array([0.2, 1, 1, 1, 0.5]) * 1e-5

                    def f(v):
                        q = dict(zip(IK_KEYS, v), roll=roll)
                        c = (np.sum((tip(q) - target) ** 2) * 1e4
                             + np.sum(w * (np.array(v) - [q0[k] for k in IK_KEYS]) ** 2))
                        if down:
                            c += 50.0 * (1.0 + tip.pointing(q)[2])  # 0 when pointing straight down
                        return c

                    r = minimize(f, np.clip(v0, [b[0] for b in bounds], [b[1] for b in bounds]),
                                 bounds=bounds, method="L-BFGS-B")
                    q = dict(zip(IK_KEYS, r.x), roll=roll)
                    err = float(np.linalg.norm(tip(q) - target))
                    if err > 0.002 or (down and tip.down_error_deg(q) > 2.0):
                        continue
                    if m.problems(q):
                        continue
                    travel = sum(abs(q[k] - q0[k]) * (0.3 if k == "x" else 1) for k in IK_KEYS)
                    if best is None or travel < best[0]:
                        best = (travel, q, err)
    return best


def align(m, tip, target, q0, qt, axis):
    """From a pointing-down solution qt, turn the roll so the two fingers sit side by side
    along the base's x or y axis, re-fitting all joints so the tip stays on target. The
    fingers look the same half a turn round, so the smaller safe roll move is taken."""
    lo = np.array([s.SOFT_LIMITS[k][0] for k in ALL_KEYS]) + LIMIT_INSET_DEG
    hi = np.array([s.SOFT_LIMITS[k][1] for k in ALL_KEYS]) - LIMIT_INSET_DEG
    line = tip.finger_line(axis)
    across = np.array([-line[1], line[0], 0.0])

    def f(v):
        q = dict(zip(ALL_KEYS, v))
        return np.r_[(tip(q) - target) * 10, tip.pointing(q)[:2], tip.jaw_axis(q) @ across]

    found = []
    for r0 in range(-165, 166, 30):
        v0 = np.clip([qt[k] for k in IK_KEYS] + [r0], lo + 0.01, hi - 0.01)
        v = least_squares(f, v0, bounds=(lo, hi), x_scale=30.0, max_nfev=30).x
        q = dict(zip(ALL_KEYS, (float(u) for u in v)))
        err = float(np.linalg.norm(tip(q) - target))
        if err > 0.002 or tip.down_error_deg(q) > 2.0 or tip.align_error_deg(q, axis) > 1.0:
            continue
        # Least travel, but prefer the wrist near its middle: otherwise it ends up far round
        # and has a long way to turn back (column 1, 2026-12-24: 154 deg).
        found.append((sum(abs(q[k] - q0[k]) * (0.3 if k == "x" else 1) for k in ALL_KEYS)
                      + 0.25 * abs(q["roll"] - s.ROLL_OFFSET_DEG), q, err))
    for t, q, err in sorted(found, key=lambda e: e[0]):
        if not m.problems(q):
            return t, q, err
    return None


def plus(raw, deltas):
    return {k: raw[k] + deltas.get(k, 0) for k in raw}


def lift_plan(m, tip, raw0, top_z):
    """Straight up from raw0 to top_z (base frame), same gripper direction, as short moves
    whose real path (each motor at its own whole-number speed) stays within LIFT_DRIFT_M of
    vertical. -> (list of raw deltas, raw at the end). Stops lower if out of reach."""
    q0 = s.raw_to_q(raw0)
    p0 = tip(q0)
    R0 = m.link_tfs(q0)["Link_6_1"][:3, :3]
    here = np.array([q0[k] for k in ALL_KEYS])         # a start nearer a limit than that is allowed
    lo = np.minimum(np.array([s.SOFT_LIMITS[k][0] for k in ALL_KEYS]) + LIMIT_INSET_DEG, here)
    hi = np.maximum(np.array([s.SOFT_LIMITS[k][1] for k in ALL_KEYS]) - LIMIT_INSET_DEG, here)

    def pose(z, start):
        want = np.array([p0[0], p0[1], z])
        v0 = np.clip([start[k] for k in ALL_KEYS], lo + 0.001, hi - 0.001)

        def f(v):
            T = m.link_tfs(dict(zip(ALL_KEYS, v)))["Link_6_1"]
            return np.r_[((T @ tip.local)[:3] - want) * 10, (T[:3, :3] @ R0.T - np.eye(3)).ravel(),
                         (v - v0) * 2e-5]          # last: no needless A/roll trade-offs

        q = dict(zip(ALL_KEYS, (float(u) for u in least_squares(
            f, v0, bounds=(lo, hi), x_scale=10.0, max_nfev=40).x)))
        R = m.link_tfs(q)["Link_6_1"][:3, :3]
        ok = np.linalg.norm(tip(q) - want) < 0.001 and (np.trace(R @ R0.T) - 1) / 2 > math.cos(math.radians(1.5))
        return q if ok else None

    def straight(raw, q, step):
        """Deltas for one rise of `step`, or None if it is unreachable, unsafe or not vertical."""
        q1 = pose(tip(q)[2] + step, q)
        if q1 is None:
            return None
        d = {k: int(round(v)) for k, v in motion.deltas_for(q, q1).items() if abs(v) >= 20}
        if not d:
            return None
        path = motion.timed_path(raw, d, motion.plan_speeds(d)[0])
        pts = np.array([tip(s.raw_to_q(r)) for r in path])
        if np.hypot(pts[:, 0] - p0[0], pts[:, 1] - p0[1]).max() > LIFT_DRIFT_M:
            return None
        try:
            m.check_configs(path)
        except s.Unsafe:
            return None
        return d

    raw, moves = dict(raw0), []
    while len(moves) < 40:
        q = s.raw_to_q(raw)
        left = top_z - tip(q)[2]
        if left < 0.002:
            break
        for step in (left, left / 2, left / 4, 0.010, 0.005):      # the longest that stays vertical
            d = straight(raw, q, step) if 0.002 <= step <= left else None
            if d:
                break
        if not d:
            break
        moves.append(d)
        raw = plus(raw, d)
    return moves, raw


def leg(raw, key, dq):
    """One planned move: new raw, and the script command for it."""
    r = dict(raw)
    if key == "tilt":
        sd = dq / s.TILT_PER_SCALE_DEG                  # paired motor-scale degrees
        db = sd * s.cpd("b") / s.SIGN["tilt"]
        r["b"] += db
        r["c"] -= db
        cdir = "ccw" if -db > 0 else "cw"
        bdir = "cw" if db > 0 else "ccw"
        cmd = ["joint_pair_move.py", "c", cdir, f"{abs(sd):.3f}", "b", bdir, f"{abs(sd):.3f}",
               "--speed", str(SPEED["tilt"]), "--leave-coils", "on",
               "--csv", f"/tmp/goto_xyz_tilt_{int(time.time())}.csv"]
    elif key == "roll":
        sd = dq / s.ROLL_PER_SCALE_DEG
        d = sd * s.cpd("b") * s.SIGN["roll"]
        r["b"] += d
        r["c"] += d
        cmd = ["joint_pair_move.py", "c", "ccw" if d > 0 else "cw", f"{abs(sd):.3f}",
               "b", "cw" if d > 0 else "ccw", f"{abs(sd):.3f}", "--speed", str(SPEED["tilt"]),
               "--leave-coils", "on", "--csv", f"/tmp/goto_xyz_roll_{int(time.time())}.csv"]
    else:
        d = s.SIGN[key] * dq * s.cpd(key)
        r[key] += d
        rising = s.RAW_RISING[key]
        direction = rising if d > 0 else ("cw" if rising == "ccw" else "ccw")
        cmd = ["joint_move.py", key, direction, f"{abs(dq):.3f}", "--speed", str(SPEED[key])]
        if key in HOLD:
            cmd += ["--leave-coils", "on"]
    return r, cmd


def plan(m, raw0, qt):
    q0 = s.raw_to_q(raw0)
    moves = {k: qt[k] - q0[k] for k in ALL_KEYS if abs(qt[k] - q0[k]) >= 0.05}
    memo = {}
    for order in ORDERS:
        steps, raw, ok = [], dict(raw0), True
        prefix = ()
        for k in order:
            if k not in moves:
                continue
            prefix += (k,)
            r1, cmd = leg(raw, k, moves[k])
            if prefix not in memo:
                try:
                    m.check_path(raw, r1)
                    memo[prefix] = None
                except s.Unsafe as e:
                    memo[prefix] = str(e)
            if memo[prefix] is not None:
                ok = False
                break
            steps.append((k, moves[k], cmd))
            raw = r1
        if ok:
            return steps, None
    return None, memo


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("x", type=float, nargs="?")
    ap.add_argument("y", type=float, nargs="?")
    ap.add_argument("z", type=float, nargs="?")
    ap.add_argument("--units", choices=sorted(UNITS), default="in")
    ap.add_argument("--yes", action="store_true", help="do not ask before moving")
    ap.add_argument("--dry-run", action="store_true", help="plan and check only")
    ap.add_argument("--sequential", action="store_true",
                    help="one joint at a time instead of all together")
    ap.add_argument("--down", action="store_true",
                    help="point the gripper straight down (within 2 deg), e.g. to grab from above")
    ap.add_argument("--home", action="store_true", help="go to the zeros instead of a point")
    ap.add_argument("--align", choices=["x", "y"],
                    help="point straight down with the two fingers side by side along this base axis")
    ap.add_argument("--touch", action="store_true",
                    help="let the pen tip reach the surface (for writing); otherwise it keeps "
                         f"{s.PEN_MARGIN * 1000:.0f} mm clear")
    a = ap.parse_args()
    if a.align:
        a.down = True
    if not a.home and a.z is None:
        ap.error("give x y z, or --home")
    if a.touch:
        s.PEN_MARGIN = s.PEN_TOUCH_MARGIN
    m = s.model()
    tip = Tip(m)
    if a.home:
        q_home = dict({k: 0.0 for k in IK_KEYS}, roll=HOME_ROLL)
        target = tip(q_home)
        a.x, a.y, a.z = target / UNITS[a.units]
    else:
        target = np.array([a.x, a.y, a.z]) * UNITS[a.units]
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        raw0 = s.read_all(bus, query)
    finally:
        bus.shutdown()
    why = s.trust_problem(raw0)
    if why:
        sys.exit(f"positions not trusted: {why}.\n    {s.REMEDY}")
    q0 = s.raw_to_q(raw0)
    now = tip(q0)
    print(f"tip now:  x {now[0] / UNITS[a.units]:.2f}  y {now[1] / UNITS[a.units]:.2f}  "
          f"z {now[2] / UNITS[a.units]:.2f} {a.units}")
    print(f"target:   x {a.x:.2f}  y {a.y:.2f}  z {a.z:.2f} {a.units}")

    print("solving ...", flush=True)
    raw_live, lift = raw0, []
    top = s.model().floor_z + LIFT_CLEAR_M
    over_it = (np.hypot(*(target - now)[:2]) < 0.0025 and not a.home
               and (not a.down or tip.down_error_deg(q0) < 2.0)
               and (not a.align or tip.align_error_deg(q0, a.align) < 2.0))
    if over_it:                        # straight up or down over the same spot
        top = max(now[2], target[2])
    if now[2] < top - 0.002:
        lift, raw0 = lift_plan(m, tip, raw0, top)
        q0 = s.raw_to_q(raw0)
        h = (tip(q0)[2] - m.floor_z) / 0.0254
        print(f"lift:     straight up first, to {h:.1f} in above the table ({len(lift)} short moves)"
              + ("" if h > (top - m.floor_z) / 0.0254 - 0.1 else "  -- that is as high as it can go from here"))
    if a.home:
        sol = (0.0, q_home, 0.0)
    else:
        sol = solve(m, tip, target, q0, a.down)
    if sol is not None and a.align:
        sol = align(m, tip, target, q0, sol[1], a.align)
    if sol is None:
        sys.exit("No safe pose puts the tip there" + (" pointing down" if a.down else "")
                 + (f" with the fingers along {a.align}" if a.align else "")
                 + ": out of reach, or every solution breaks a soft limit or comes within the "
                 "margins (30 mm of the surface, 15 mm between parts).")
    _, qt, err = sol
    print("pose:     " + "  ".join(f"{k} {qt[k]:+.1f}" for k in IK_KEYS + ["roll"])
          + f"   (model error {err * 1000:.1f} mm, gripper "
          + f"{tip.down_error_deg(qt):.1f} deg from straight down)")

    if a.align:
        print(f"fingers:  side by side along {a.align} (within {tip.align_error_deg(qt, a.align):.1f} deg)")

    if not lift and all(abs(v) < 20 for v in motion.deltas_for(q0, qt).values()):
        print("already there: nothing to move.")
        return
    # A low target is reached from straight above: plan the rise from it, then run it backwards.
    lower = []
    if not a.home and target[2] < top - 0.002:
        ups, raw_above = lift_plan(m, tip, plus(raw0, motion.deltas_for(q0, qt)), top)
        r = raw_above
        for d in reversed(ups):
            d = {k: -v for k, v in d.items()}
            try:
                m.check_configs(motion.timed_path(r, d, motion.plan_speeds(d)[0]))
            except s.Unsafe as e:
                sys.exit(f"Coming straight down onto that point is not safe: {e}")
            lower.append(d)
            r = plus(r, d)
        qt = s.raw_to_q(raw_above)
        h = (tip(qt)[2] - m.floor_z) / 0.0254
        print(f"approach: from {h:.1f} in above the table, then straight down ({len(lower)} short moves)")

    def straight_moves(raw, moves, what):
        want = dict(raw)
        for i, d in enumerate(moves, 1):
            want = plus(want, d)
            live = s.read_all(bus, query)
            motion.move_together(bus, {k: want[k] - live[k] for k in want}, label=f"  {what} {i}/{len(moves)}: ")

    def do_lift():
        straight_moves(raw_live, lift, "lift")

    def do_lower():
        straight_moves(raw_above if lower else {}, lower, "down")

    together = None
    if not a.sequential:
        d_all = motion.deltas_for(q0, qt)
        try:
            m.check_path(raw0, {k: raw0[k] + d_all.get(k, 0) for k in raw0})
            together = d_all
        except s.Unsafe as e:
            print(f"all-together path not safe ({e}); planning one joint at a time")
    if together is not None:
        t_exp = 0.0
        for d in [*lift, together, *lower]:
            d = {k: v for k, v in d.items() if abs(v) >= 20}
            t_exp += motion.plan_speeds(d)[1] if d else 0.0      # nothing to do: already above it
        print(f"moves: all joints together, about {t_exp:.0f}s of motion in all")
        if a.dry_run:
            print("DRY RUN: nothing moved.")
            return
        if not a.yes and input("Run? [y/N] ").strip().lower() != "y":
            print("not moved.")
            return
        bus = can.interface.Bus(channel="can0", interface="socketcan")
        try:
            do_lift()
            motion.move_together(bus, motion.deltas_for(s.raw_to_q(s.read_all(bus, query)), qt), label="  ")
            do_lower()
            fin = tip(s.raw_to_q(s.read_all(bus, query)))
        except (s.Unsafe, motion.MoveError) as e:
            sys.exit(f"STOPPED: {e}")
        finally:
            bus.shutdown()
        d = np.linalg.norm(fin - target) * 1000
        print(f"done. Model says the tip is at x {fin[0] / UNITS[a.units]:.2f}  y {fin[1] / UNITS[a.units]:.2f}  "
              f"z {fin[2] / UNITS[a.units]:.2f} {a.units} ({d:.1f} mm from the target).")
        return

    steps, memo = plan(m, raw0, qt)
    if steps is None:
        reasons = sorted({v for v in memo.values() if v})
        sys.exit("The pose is safe, but no move order gets there safely:\n  " + "\n  ".join(reasons[:4]))
    print("moves:")
    for i, (k, dq, cmd) in enumerate(steps, 1):
        print(f"  {i}. {k:4s} {dq:+7.1f} deg   ->  python3 {' '.join(cmd[:-2] if cmd[0] == 'joint_pair_move.py' else cmd)}")
    if a.dry_run:
        print("DRY RUN: nothing moved.")
        return
    if not a.yes and input("Run these moves? [y/N] ").strip().lower() != "y":
        print("not moved.")
        return
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        try:
            do_lift()
        except (s.Unsafe, motion.MoveError) as e:
            sys.exit(f"STOPPED during the lift ({e}). Nothing after it was run.")
        for k, dq, cmd in steps:
            now = s.raw_to_q(s.read_all(bus, query))
            nxt = dict(now)
            nxt[k] = now[k] + dq
            try:
                motion.move_together(bus, motion.deltas_for(now, nxt), label=f"  {k}: ")
            except (s.Unsafe, motion.MoveError) as e:
                sys.exit(f"STOPPED at the {k} move ({e}). The rest were not run.")
        try:
            do_lower()
        except (s.Unsafe, motion.MoveError) as e:
            sys.exit(f"STOPPED while coming down ({e}).")
    finally:
        bus.shutdown()
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        fin = tip(s.raw_to_q(s.read_all(bus, query)))
    finally:
        bus.shutdown()
    d = np.linalg.norm(fin - target) * 1000
    print(f"done. Model says the tip is at x {fin[0] / UNITS[a.units]:.2f}  y {fin[1] / UNITS[a.units]:.2f}  "
          f"z {fin[2] / UNITS[a.units]:.2f} {a.units} ({d:.1f} mm from the target). Measure the real one.")


if __name__ == "__main__":
    main()
