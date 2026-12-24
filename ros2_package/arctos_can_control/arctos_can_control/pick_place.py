#!/usr/bin/env python3
"""Every move the go-to app makes: planned whole, then run in one go, all joints together.

    python3 pick_place.py --go X Y Z x                       # tip to a point, pointing down
    python3 pick_place.py --pick X Y Z x                     # pick it up, back to Ready
    python3 pick_place.py --place X Y Z y                    # set down what it holds, back to Ready
    python3 pick_place.py --pick X Y Z x --place X Y Z y     # pick here, set down there, Ready
    python3 pick_place.py --ready                            # the Ready pose
    python3 pick_place.py --home                             # the zeros, then open the gripper
    ... --dry-run                                            # plan, check and time it; move nothing

Inches, base frame (z too); the last letter is the axis the fingers line up along.

READY is where picks start and end. Y may not run faster than motion.SPEED_CAP (its gears
slip), and from the zeros a low spot needs about 70 deg of Y: 57 s on its own. Ready
has Y already lowered and the base turned to the work area, about 6 in above the table.

Every leg is planned and checked before anything moves:
  * a tip lower than 5 in above the table goes straight up to 5 in first, and a lower
    target is reached from 5 in straight above it (goto_xyz.lift_plan);
  * the rest is one move with all joints together, or two by way of Ready if the direct
    path is not safe. If neither is safe, nothing moves.
motion.move_together checks each move again as it starts, retries stalls, and reports
through notify.py. Anything that fails ends the run there. The gripper cannot feel whether
it holds the piece. Set down at the height it was picked at if both surfaces are level.

--standby: load everything, then wait for the arguments as one JSON line on stdin. The app
keeps one of these waiting, so a button does not cost several seconds of start-up.
"""
import argparse
import json
import math
import sys
import time

import numpy as np

import can

import arm_safety as s
import goto_xyz as g
import motion
import pick

IN = 0.0254
READY = {"x": -244.0, "y": 47.0, "z": 21.0, "a": 0.0, "tilt": -22.0,
         "roll": s.ROLL_OFFSET_DEG + 19.0 * s.SIGN["roll"]}      # 19 deg past C's sensor
HOME = dict({k: 0.0 for k in g.IK_KEYS}, roll=g.HOME_ROLL)
GRIP_S = 1.0             # time for the servo to get there
MOVE_EXTRA_S = 0.9       # starting, speeding up and settling, per move (for the estimate)


class Planner:
    def __init__(self):
        self.m = s.model()
        self.tip = g.Tip(self.m)
        self.top = self.m.floor_z + g.LIFT_CLEAR_M

    def begin(self, raw):
        self.raw = dict(raw)
        self.steps = []          # ("move", label, target raw, seconds) or ("grip", name, command, wait)

    def add(self, label, target):
        d = {k: target[k] - self.raw[k] for k in target if abs(target[k] - self.raw[k]) >= 20}
        if d:
            self.steps.append(("move", label, dict(target), motion.plan_speeds(d)[1] + MOVE_EXTRA_S))
        self.raw = dict(target)

    def grip(self, name, command, wait):
        self.steps.append(("grip", name, command, wait))

    def seconds(self):
        return sum(e[3] for e in self.steps)

    def raw_for(self, q):
        return g.plus(self.raw, motion.deltas_for(s.raw_to_q(self.raw), q))

    def height(self, raw):
        return (self.tip(s.raw_to_q(raw))[2] - self.m.floor_z) / IN

    def rise(self, top):
        """Straight up to top, if the tip is lower."""
        if self.tip(s.raw_to_q(self.raw))[2] < top - 0.002:
            ups, _ = g.lift_plan(self.m, self.tip, self.raw, top)
            for i, d in enumerate(ups, 1):
                self.add(f"up {i}/{len(ups)}", g.plus(self.raw, d))
            h = self.height(self.raw)
            if h < (top - self.m.floor_z) / IN - 0.1:
                print(f"note: straight up only gets to {h:.1f} in above the table from here")

    def path_problem(self, raw, target):
        d = {k: target[k] - raw[k] for k in target if abs(target[k] - raw[k]) >= 20}
        try:
            self.m.check_path(raw, target)
            if d:
                self.m.check_configs(motion.timed_path(raw, d, motion.plan_speeds(d)[0]))
        except s.Unsafe as e:
            return str(e)
        return None

    def carry(self, label, target):
        """All joints together to target, by way of Ready if going straight there is not safe."""
        why = self.path_problem(self.raw, target)
        if why is None:
            self.add(label, target)
            return
        via = self.raw_for(READY)
        why2 = self.path_problem(self.raw, via) or self.path_problem(via, target)
        if why2:
            sys.exit(f"No safe path for '{label}', so nothing moved.\n  direct: {why}\n  by way of Ready: {why2}")
        self.add(label + ", first to Ready", via)
        self.add(label, target)

    def quick(self, target, axis):
        """reach() from a good first guess only: fast, None if that finds nothing."""
        q0 = s.raw_to_q(self.raw)
        lo, hi = s.SOFT_LIMITS["x"]
        base = math.degrees(math.atan2(target[1], target[0]))
        for x in sorted((b for b in (base - 360, base, base + 360) if lo <= b <= hi), key=lambda b: abs(b - q0["x"])):
            sol = g.align(self.m, self.tip, target, q0, dict(READY, x=x), axis)     # quick: a good first guess
            if sol:
                return sol[1]
        return None

    def suggest(self, target, axis):
        """The nearest spots that can be reached: lower, higher, or farther out or in."""
        x, y, z = target / IN
        h, rad = z - self.m.floor_z / IN, math.hypot(x, y)
        found = []

        def first(tries):
            for tx, ty, th in tries:
                if self.quick(np.array([tx, ty, th + self.m.floor_z / IN]) * IN, axis):
                    found.append(f"X {tx:.2f}  Y {ty:.2f}  Z {th:.2f}")
                    return

        first((x, y, h - d) for d in (1, 2, 3, 4, 5, 6) if h - d >= 1.5)
        if h < 2:
            first((x, y, h + d) for d in (0.5, 1, 2))
        out = 1 if rad < 14 else -1
        first((x * k, y * k, h) for k in ((rad + out * d) / max(rad, 0.1) for d in (0.5, 1, 1.5, 2, 3, 4)))
        return found

    def reach(self, name, target, axis):
        """Pose with the tip on target, pointing down, fingers along axis."""
        q = self.quick(target, axis)
        if q:
            return q
        q0 = s.raw_to_q(self.raw)
        sol = g.solve(self.m, self.tip, target, q0, True)                           # slow, thorough
        sol = sol and g.align(self.m, self.tip, target, q0, sol[1], axis)
        if not sol:
            x, y, z = target / IN
            near = self.suggest(target, axis)
            sys.exit(f"NOTHING MOVED: the arm cannot reach {name}, X {x:.2f}  Y {y:.2f}, {z - self.m.floor_z / IN:.2f} in "
                     f"above the table, pointing down with the fingers along {axis.upper()} (too close, too far, or "
                     "past a safety limit).\n" + ("Nearest that work (Z above the table):\n  " + "\n  ".join(near)
                                                if near else "Try another spot, or the other finger axis."))
        return sol[1]

    def zero_twist(self, name):
        """Zero the gripper's turn at C's sensor from here (motion.zero_twist), if turning is safe."""
        here = self.raw
        roll = motion._roll(here["b"], here["c"])
        for deg in (motion.ZERO_FROM_DEG, motion.ZERO_TO_DEG):
            n = motion.roll_counts(deg - roll)
            why = self.path_problem(here, dict(here, b=here["b"] + n, c=here["c"] + n))
            if why:
                sys.exit(f"Turning the wrist to zero it {name} is not safe, so nothing moved: {why}")
        self.steps.append(("zero", f"zero the twist {name}", None, 13.0))

    def spot(self, name, xyz, axis, zero=False):
        """To a spot: up if low, across, and straight down onto it if it is low.
        zero: zero the gripper's turn just before going down."""
        target = np.array(xyz) * IN
        q = s.raw_to_q(self.raw)
        now = self.tip(q)
        top = self.top
        if not zero and (np.hypot(*(target - now)[:2]) < 0.0025 and self.tip.down_error_deg(q) < 2.0
                and self.tip.align_error_deg(q, axis) < 2.0):       # same spot: just up or down
            top = max(now[2], target[2])
        self.rise(top)
        end = self.raw_for(self.reach(name, target, axis))
        if target[2] >= top - 0.002:
            self.carry(f"to {name}", end)
            if zero:
                self.zero_twist(f"at {name}")
            return
        ups, above = g.lift_plan(self.m, self.tip, end, top)
        downs, r = [], above
        for d in reversed(ups):
            r2 = {k: r[k] - d.get(k, 0) for k in r}
            why = self.path_problem(r, r2)
            if why:
                sys.exit(f"Coming straight down onto {name} is not safe, so nothing moved: {why}")
            downs.append(r2)
            r = r2
        if self.height(above) < (top - self.m.floor_z) / IN - 0.1:
            print(f"note: {name} is approached from {self.height(above):.1f} in above the table, not higher")
        self.carry(f"over {name}", above)
        if zero:
            if self.height(above) - self.height(end) < 1.0:
                sys.exit(f"The arm cannot wait high enough over {name} to zero the twist, so nothing moved.")
            self.zero_twist(f"over {name}")
        for i, t in enumerate(downs, 1):
            self.add(f"down {i}/{len(downs)}", t)

    def pose(self, name, q):
        self.rise(self.top)
        self.carry(f"to {name}", self.raw_for(q))


def execute(steps):
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    planned_trim = s.roll_trim
    try:
        for kind, name, what, wait in steps:
            if kind == "mark":
                print(f"== {name}: {time.time() - what['t']:.1f} s", flush=True)
                what["t"] = time.time()
            elif kind == "grip":
                a = pick.gripper(what)
                if a is None:
                    sys.exit(f"STOPPED: the gripper did not answer '{name}'. Nothing after it was run.")
                print(f"gripper {name}: {a} deg", flush=True)
                time.sleep(wait)
            elif kind == "zero":
                motion.zero_twist(bus, f"  {name}: ")          # the arm waits above, clear of the tray
            else:
                live = s.read_all(bus, motion.query)
                # The roll may have been zeroed at C's sensor since the plan was made.
                turn = motion.roll_counts(s.roll_trim - planned_trim)
                what = dict(what, b=what["b"] + turn, c=what["c"] + turn)
                motion.move_together(bus, {k: what[k] - live[k] for k in what}, label=f"  {name}: ")
        return s.read_all(bus, motion.query)
    except (s.Unsafe, motion.MoveError) as e:
        sys.exit(f"STOPPED: {e}\nNothing after it was run.")
    finally:
        bus.shutdown()


def spot(v, ap):
    try:
        xyz = [float(u) for u in v[:3]]
        if not all(math.isfinite(u) for u in xyz) or v[3] not in ("x", "y"):
            raise ValueError
    except ValueError:
        ap.error("a spot is X Y Z and then x or y")
    return xyz, v[3]


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    for name in ("--go", "--pick", "--place"):
        ap.add_argument(name, nargs=4, metavar=("X", "Y", "Z", "AXIS"))
    ap.add_argument("--twist", type=float, default=0.0, metavar="DEG",
                    help="turn the fingers this much clockwise (from above) of the axis, at the --go or --pick spot")
    ap.add_argument("--ready", action="store_true")
    ap.add_argument("--home", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(argv)
    if sum(map(bool, (a.go, a.pick or a.place, a.ready, a.home))) != 1:
        ap.error("give one of --go, --pick and/or --place, --ready, --home")
    if not abs(a.twist) <= 45:
        ap.error("--twist must be between -45 and 45")
    clock = {"t": time.time()}
    p = Planner()
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        raw = s.read_all(bus, motion.query)
    except s.Unsafe as e:
        sys.exit(f"STOPPED: {e}")
    finally:
        bus.shutdown()
    why = s.trust_problem(raw)
    if why:
        sys.exit(f"positions not trusted: {why}.\n    {s.REMEDY}")
    p.begin(raw)
    parts, last = [], 0.0

    def mark(name):
        nonlocal last
        parts.append(f"{name} {p.seconds() - last:.0f} s")
        last = p.seconds()
        p.steps.append(("mark", name, clock, 0.0))

    p.tip.twist_cw = a.twist
    if a.go:
        p.spot("the target", *spot(a.go, ap))
        mark("go")
    if a.pick:
        p.grip("open", pick.OPEN, 0.0)              # it opens on the way there
        p.spot("the piece", *spot(a.pick, ap), zero=True)      # right before the grab (owner, 2026-12-24)
        p.grip("closed", pick.CLOSE, GRIP_S)
        mark("pick")
    p.tip.twist_cw = 0.0
    if a.place:
        p.spot("the place spot", *spot(a.place, ap))
        p.grip("open", pick.OPEN, GRIP_S)
        mark("place")
    if a.pick or a.place or a.ready:
        p.pose("Ready", READY)
        mark("to Ready")
    if a.home:
        p.pose("home (zeros)", HOME)
        p.grip("open", pick.OPEN, 0.0)       # always open at home (owner, 2026-12-24); not at Ready
        mark("home")
    print(f"plan: {', '.join(parts)}  ({sum(e[0] == 'move' for e in p.steps)} moves, all joints together; "
          f"planned in {time.time() - clock['t']:.1f} s)", flush=True)
    if a.dry_run:
        print("DRY RUN: nothing moved.")
        return
    raw = execute(p.steps)
    t = p.tip(s.raw_to_q(raw)) / IN
    print(f"done. Model says the tip is at x {t[0]:.2f}  y {t[1]:.2f}, {p.height(raw):.2f} in above the table."
          + (" Check that the piece is where it should be." if a.place
             else " Check that the piece is in the gripper." if a.pick else ""), flush=True)


if __name__ == "__main__":
    if sys.argv[1:] == ["--standby"]:
        s.model()
        line = sys.stdin.readline()
        if line.strip():
            main(json.loads(line))
    else:
        main(sys.argv[1:])
