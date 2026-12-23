#!/usr/bin/env python3
"""Move the gripper's tip to an x, y, z point in the base frame.

    python3 goto_xyz.py 0 15 2                 # inches (default)
    python3 goto_xyz.py 0 381 51 --units mm
    python3 goto_xyz.py 10 0 12 --dry-run      # plan and check only, move nothing
    python3 goto_xyz.py 0 15 4 --down          # gripper pointing straight down, to grab
    python3 goto_xyz.py 0 15 4 --align x       # straight down, fingers side by side along x (or y)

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
     Speed caps: Y 25 (its gears slip above that), the others 40.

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
# --align keeps the roll below C's roll sensor (roll 0, a few deg wide): moves stop on it, and
# C's driver will not turn ccw while on it (2026-12-23).
ALIGN_ROLL_MAX = -4.0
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

    def align_error_deg(self, q, axis):
        """Angle between the fingers' line and the base's x or y axis (either way round)."""
        return math.degrees(math.acos(min(1.0, abs(self.jaw_axis(q)["xy".index(axis)]))))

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
                    bounds = [lim[k] for k in IK_KEYS]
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
                    probs, _ = m.evaluate(q)
                    if probs:
                        continue
                    travel = sum(abs(q[k] - q0[k]) * (0.3 if k == "x" else 1) for k in IK_KEYS)
                    if best is None or travel < best[0]:
                        best = (travel, q, err)
    return best


def align(m, tip, target, q0, qt, axis):
    """From a pointing-down solution qt, turn the roll so the two fingers sit side by side
    along the base's x or y axis, re-fitting all joints so the tip stays on target. The
    fingers look the same half a turn round, so the smaller safe roll move is taken."""
    lo = np.array([s.SOFT_LIMITS[k][0] for k in ALL_KEYS])
    hi = np.array([s.SOFT_LIMITS[k][1] for k in ALL_KEYS])
    hi[ALL_KEYS.index("roll")] = ALIGN_ROLL_MAX
    other = 1 - "xy".index(axis)

    def f(v):
        q = dict(zip(ALL_KEYS, v))
        return np.r_[(tip(q) - target) * 10, tip.pointing(q)[:2], tip.jaw_axis(q)[other]]

    found = []
    for r0 in range(-165, -4, 30):
        v0 = np.clip([qt[k] for k in IK_KEYS] + [r0], lo + 0.01, hi - 0.01)
        v = least_squares(f, v0, bounds=(lo, hi), x_scale=30.0, max_nfev=30).x
        q = dict(zip(ALL_KEYS, (float(u) for u in v)))
        err = float(np.linalg.norm(tip(q) - target))
        if err > 0.002 or tip.down_error_deg(q) > 2.0 or tip.align_error_deg(q, axis) > 1.0:
            continue
        found.append((sum(abs(q[k] - q0[k]) * (0.3 if k == "x" else 1) for k in ALL_KEYS), q, err))
    for t, q, err in sorted(found, key=lambda e: e[0]):
        if not m.evaluate(q)[0]:
            return t, q, err
    return None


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
    ap.add_argument("x", type=float)
    ap.add_argument("y", type=float)
    ap.add_argument("z", type=float)
    ap.add_argument("--units", choices=sorted(UNITS), default="in")
    ap.add_argument("--yes", action="store_true", help="do not ask before moving")
    ap.add_argument("--dry-run", action="store_true", help="plan and check only")
    ap.add_argument("--sequential", action="store_true",
                    help="one joint at a time instead of all together")
    ap.add_argument("--down", action="store_true",
                    help="point the gripper straight down (within 2 deg), e.g. to grab from above")
    ap.add_argument("--align", choices=["x", "y"],
                    help="point straight down with the two fingers side by side along this base axis")
    ap.add_argument("--touch", action="store_true",
                    help="let the pen tip reach the surface (for writing); otherwise it keeps "
                         f"{s.PEN_MARGIN * 1000:.0f} mm clear")
    a = ap.parse_args()
    if a.align:
        a.down = True
    if a.touch:
        s.PEN_MARGIN = s.PEN_TOUCH_MARGIN
    target = np.array([a.x, a.y, a.z]) * UNITS[a.units]

    m = s.model()
    tip = Tip(m)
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
    sol = solve(m, tip, target, q0, a.down)
    if sol is not None and a.align:
        sol = align(m, tip, target, q0, sol[1], a.align)
    if sol is None:
        sys.exit("No safe pose puts the tip there" + (" pointing down" if a.down else "")
                 + (f" with the fingers along {a.align} (the roll must stay off its sensor; "
                    "try the other axis or a point an inch or two away)" if a.align else "")
                 + ": out of reach, or every solution breaks a soft limit or comes within the "
                 "margins (30 mm of the surface, 15 mm between parts).")
    _, qt, err = sol
    print("pose:     " + "  ".join(f"{k} {qt[k]:+.1f}" for k in IK_KEYS + ["roll"])
          + f"   (model error {err * 1000:.1f} mm, gripper "
          + f"{tip.down_error_deg(qt):.1f} deg from straight down)")

    if a.align:
        print(f"fingers:  side by side along {a.align} (within {tip.align_error_deg(qt, a.align):.1f} deg)")

    if all(abs(v) < 20 for v in motion.deltas_for(q0, qt).values()):
        print("already there: nothing to move.")
        return
    together = None
    if not a.sequential:
        d_all = motion.deltas_for(q0, qt)
        try:
            m.check_path(raw0, {k: raw0[k] + d_all.get(k, 0) for k in raw0})
            together = d_all
        except s.Unsafe as e:
            print(f"all-together path not safe ({e}); planning one joint at a time")
    if together is not None:
        sp, t_exp = motion.plan_speeds({k: v for k, v in together.items() if abs(v) >= 20})
        print(f"moves: all joints together, about {t_exp:.1f}s of motion")
        if a.dry_run:
            print("DRY RUN: nothing moved.")
            return
        if not a.yes and input("Run? [y/N] ").strip().lower() != "y":
            print("not moved.")
            return
        bus = can.interface.Bus(channel="can0", interface="socketcan")
        try:
            motion.move_together(bus, together, label="  ")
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
        for k, dq, cmd in steps:
            now = s.raw_to_q(s.read_all(bus, query))
            nxt = dict(now)
            nxt[k] = now[k] + dq
            try:
                motion.move_together(bus, motion.deltas_for(now, nxt), label=f"  {k}: ")
            except (s.Unsafe, motion.MoveError) as e:
                sys.exit(f"STOPPED at the {k} move ({e}). The rest were not run.")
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
