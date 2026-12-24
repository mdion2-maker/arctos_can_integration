#!/usr/bin/env python3
"""Move several joints at once, in one process, with arm_safety's checks.

    from motion import move_together
    move_together(bus, {"y": -100000, "z": 20000, "b": 5000, "c": -5000})

Every motor gets a speed that makes it finish at the same moment as the slowest one,
so the joints move together along the straight-in-counts path that
arm_safety.check_path checks. Per-motor caps (SPEED_CAP) still apply: Y's 25 is
measured (its gears slip above it), so a long Y move sets the pace.

Stops every moving motor (0xF7) if:
  * a motor makes no progress for 2 s (stall, bind, C's CW catch): it is backed off 1 deg
    and tried again, up to 3 times a move, then notify.py reports that the arm cannot move;
  * another program sends 0xF7 (the app's STOP): never retried;
  * motors fall out of step: progress fractions more than SYNC_TOL apart, or the
    wrist pair B/C more than 1 scale degree apart (one motor alone twists the wrist);
  * an endstop input goes low on a moving joint, or on B during a wrist move;
  * a joint goes more than 1 deg past its soft limit;
  * a motor stops answering, or the move overruns its expected time.
Gravity-loaded joints (Y, Z, A, B, C) keep their coils on afterwards, even after a
stop, so the arm does not drop. X is released.

Also a command line for a quick joint-space move (URDF degrees, relative):
    python3 motion.py y +5 z -3        # moves Y and Z together
"""
import signal
import sys
import time

import can

import arm_safety as s
import notify
from joint_move import JOINTS, io_mask

USTEP_REV = 3200
ACCEL = 2
# y: 30 at the owner's request (2026-12-23). Earlier tests had its gears slipping above 25,
# which the encoder cannot see: if heights come out wrong after moves, go back to 25.
SPEED_CAP = {"x": 40, "y": 30, "z": 40, "a": 40, "b": 40, "c": 40}
HOLD = {"y", "z", "a", "b", "c"}
# A motor is "behind" if it trails its own planned position by more than this
# (joint degrees on its own scale): the planned position assumes instant speed, so
# the tolerance also covers the acceleration ramp.
BEHIND_DEG = {"x": 4.0, "y": 3.0, "z": 3.0, "a": 4.0, "b": 2.0, "c": 2.0}
IDLE = 0b11
# A motor counts as arrived within this many counts of its target: 0.03 joint deg,
# at least 30. The high-ratio drivers (Y, Z 150:1) often settle 100-150 counts short,
# and a short piece could then never "arrive" and was taken for a stall (2026-12-22).
DONE_TOL = {m: max(30, int(0.03 * s.cpd(m))) for m in ("x", "y", "z", "a", "b", "c")}
# Within this (0.1 joint deg) and still for 0.3 s also counts as arrived; a stall is
# only a stop farther out than this.
NEAR = {m: int(0.1 * s.cpd(m)) for m in ("x", "y", "z", "a", "b", "c")}
# Long X swings run at this speed instead of being slowed to finish with the others.
X_FAST_SPEED = 30
X_FAST_MIN_DEG = 20.0


# Wrist self-check (owner, 2026-12-24). C's input trips once per gripper turn. Homing sets
# roll 0 where it trips with the roll RISING, so every later rising pass must trip near 0; if
# not, the wrist has drifted, which the motors' encoders cannot see. Up to WRIST_CHECK_DEG the
# roll is zeroed again there (arm_safety.roll_trim) and the gripper straightened; more than
# that is a skipped belt, which puts the tilt out too, so the run stops. Falling passes meet the
# magnet's other edges, whose place is not calibrated yet: they are printed, not judged.
WRIST_CHECK_DEG = 4.0        # real gripper degrees; homing itself repeats to about 1
WRIST_FIX_DEG = 0.5          # straighten the gripper at once if it is off by this much
# A fast pass reads the sensor only to about 1 deg (2026-12-24: +1.3 read, no real drift), so
# it moves the zero only for more than this. zero_twist() creeps through and always sets it.
FAST_PASS_DEG = 1.5
ZERO_SPEED = 15              # motor rpm for that creep: about 3 deg of gripper a second
ZERO_FROM_DEG, ZERO_TO_DEG = -12.0, 5.0


def _roll(b, c):
    """Real gripper roll in degrees from where C's sensor last tripped."""
    return (b + c) / 2 / s.cpd("b") * s.ROLL_PER_SCALE_DEG - s.roll_trim


def roll_counts(deg):
    """Counts to add to both B and C to turn the gripper by deg (real)."""
    return deg / s.ROLL_PER_SCALE_DEG * s.cpd("b")


def wrist_check(first, last, edges, slow=False):
    """edges: [(roll, tripped)] seen from roll first to last, all from the present zero.
    -> (text or None, problem or None, how far off the zero is or None)"""
    if last > first:
        trips = [e for e, on in edges if on]
        if trips:
            off = min(trips, key=abs)
            text = f"wrist check: C's sensor tripped {off:+.1f} deg from where it should"
            if not slow and abs(off) < FAST_PASS_DEG:
                return text + " (OK: a fast pass cannot tell closer)", None, None
            if abs(off) <= WRIST_CHECK_DEG:
                return text + ": zeroed there", None, off
            return text, (f"the gripper's turn is about {abs(off):.0f} deg off (C's sensor): a wrist belt has probably "
                          "skipped, so its tilt may be off too. Check the belts, then Re-Home"), None
        if first < -10 and last > 10:
            return None, ("the gripper turned past C's sensor without tripping it: a wrist belt has probably skipped, "
                          "or the sensor is not reading. Check them, then Re-Home"), None
    elif edges:
        return "wrist check: turning back, C's sensor changed at " + ", ".join(
            f"{e:+.1f} ({'on' if on else 'off'})" for e, on in edges) + " deg (not judged)", None, None
    return None, None, None


class MoveError(Exception):
    """motor: the one that stalled, if backing it off and retrying makes sense.
    last: {motor: raw} at the stop. commanded: someone sent a stop, so no retry or notice."""

    def __init__(self, why, motor=None, last=None, commanded=False):
        super().__init__(why)
        self.motor, self.last, self.commanded = motor, last or {}, commanded


# CAN IDs that another program (the app's STOP, cansend) has sent 0xF7 to since this one
# started. Our own frames are not echoed back to us. A stop looks just like a stall, so
# without this a retry would restart an arm that someone had stopped.
_outside_stop = set()


def _note_stop(r):
    if len(r.data) == 2 and r.data[0] == 0xF7:       # 2 bytes: a command, not a driver's reply
        _outside_stop.add(r.arbitration_id)


def _send(bus, i, d):
    bus.send(can.Message(arbitration_id=i, data=d + [(i + sum(d)) & 0xFF], is_extended_id=False))


def _query(bus, i, op, timeout=0.05):
    while (r := bus.recv(0.0)) is not None:
        _note_stop(r)
    _send(bus, i, [op])
    end = time.time() + timeout
    while time.time() < end:
        r = bus.recv(max(0.0, end - time.time()))
        if r is not None:
            _note_stop(r)
        if r is not None and r.arbitration_id == i and r.data[0] == op:
            if len(r.data) == 8:
                return int.from_bytes(r.data[1:7], "big", signed=True)
            if len(r.data) == 3:
                return r.data[1]
    return None


def query(bus, i, op, timeout=0.25):
    return _query(bus, i, op, timeout)


def plan_speeds(deltas):
    """Speeds (motor rpm, whole numbers) so the motors finish as close together as
    rounding allows. Returns (speeds, seconds until the last one finishes)."""
    revs = {m: abs(d) / s.CPR for m, d in deltas.items()}
    t = max(revs[m] / SPEED_CAP[m] * 60.0 for m in revs)     # the slowest motor at its cap
    speeds = {m: max(1, min(SPEED_CAP[m], round(revs[m] / t * 60.0))) for m in revs}
    return speeds, max(durations(deltas, speeds).values())


def durations(deltas, speeds):
    return {m: abs(d) / s.CPR / speeds[m] * 60.0 for m, d in deltas.items()}


def timed_path(raw0, deltas, speeds, step_deg=1.0):
    """The configurations the arm passes through, each motor at its own constant
    speed (rounding means they need not finish together)."""
    T = durations(deltas, speeds)
    tmax = max(T.values())
    q0 = s.raw_to_q(raw0)
    q1 = s.raw_to_q({k: raw0[k] + deltas.get(k, 0) for k in raw0})
    n = max(2, int(max(abs(q1[k] - q0[k]) for k in q0) / step_deg) * 2 + 2)
    out = []
    for i in range(n + 1):
        t = tmax * i / n
        out.append({k: raw0[k] + (deltas[k] * min(1.0, t / T[k]) if k in deltas else 0) for k in raw0})
    return out


# Any motor that stalls or falls behind is backed off a little and tried again, then the
# move is finished. Owner: 2026-12-22 for C's catch, 2026-12-24 for every motor.
# Never retried: endstops, soft limits, a silent driver, or a 0xF7 stop from anywhere.
BACKOFF_DEG = 1.0        # motor-scale degrees, opposite the direction of travel
STALL_RETRIES = 3        # per move, all motors together
JUMP_DEG = 2.0           # position changed more than this since the stall: driver reset


def move_together(bus, deltas, allow_untrusted=False, verbose=True, label="", cap=None):
    """deltas: {motor: signed raw counts}. Raises s.Unsafe before moving, MoveError on a stop.
    A motor that stalls is backed off, brought level with the rest of the move on its own,
    and the move is finished (up to STALL_RETRIES stalls in all). If the arm still cannot
    move, notify.robot_cannot_move is called before the error is raised.
    cap: top speed for every motor (motor rpm), for a slow careful move."""
    try:
        trim = s.roll_trim
        took = _move_with_retries(bus, deltas, allow_untrusted, verbose, label, cap=cap)
        off = s.roll_trim - trim
        if abs(off) >= WRIST_FIX_DEG and not allow_untrusted:     # the roll was zeroed on the way
            print(f"{label}straightening the gripper by {off:+.1f} deg", flush=True)
            time.sleep(0.3)
            _move_with_retries(bus, {"b": roll_counts(off), "c": roll_counts(off)}, False, verbose,
                               label + "  straighten: ", check_wrist=False)
        return took
    except (s.Unsafe, MoveError) as e:
        if not getattr(e, "commanded", False):
            notify.robot_cannot_move(str(e))
        raise


def zero_twist(bus, label=""):
    """Zero the gripper's turn at C's sensor, slowly, and turn back to where it was. Wrist only,
    so call it with the arm up and clear. The tilt is not re-homed: its sensor is far away."""
    def turn_to(deg, **kw):
        raw = s.read_all(bus, query)
        n = roll_counts(deg - _roll(raw["b"], raw["c"]))
        move_together(bus, {"b": n, "c": n}, label=label, **kw)

    raw = s.read_all(bus, query)
    back_to = _roll(raw["b"], raw["c"])
    zeros = _zeroed[0]
    turn_to(ZERO_FROM_DEG)
    turn_to(ZERO_TO_DEG, cap=ZERO_SPEED)
    if _zeroed[0] == zeros:
        why = ("C's sensor did not trip where the gripper's twist is zero: a wrist belt has probably skipped, "
               "or the sensor is not reading. Check them, then Re-Home")
        notify.robot_cannot_move(why)
        raise MoveError(why)
    turn_to(back_to)


_zeroed = [0]                # how often the twist has been zeroed since this program started


def _move_with_retries(bus, deltas, allow_untrusted, verbose, label, check_wrist=True, cap=None):
    deltas = {m: int(round(d)) for m, d in deltas.items() if abs(d) >= 20}
    if not deltas:
        return None
    start = s.read_all(bus, query)
    target = {m: start[m] + d for m, d in deltas.items()}
    t_start = time.time()
    tries = 0
    stuck = None
    while True:
        try:
            if stuck:
                # Back the stuck motor off, then it alone to where the rest of the move got to.
                now = s.read_all(bus, query)
                dm = target[stuck] - start[stuck]
                others = [abs(now[m] - start[m]) / abs(target[m] - start[m])
                          for m in target if m != stuck]
                match = start[stuck] + dm * (min(1.0, max(others)) if others else 1.0)
                back = -int(round(BACKOFF_DEG * s.cpd(stuck))) * (1 if dm > 0 else -1)
                name = stuck.upper()
                print(f"{label}{name} stalled (retry {tries} of {STALL_RETRIES}): backing it off "
                      f"{BACKOFF_DEG} deg, then trying again", flush=True)
                _move_once(bus, {stuck: back}, allow_untrusted, verbose, f"{label}  {name} back: ")
                now = s.read_all(bus, query)
                _move_once(bus, {stuck: match - now[stuck]}, allow_untrusted, verbose,
                           f"{label}  {name} through: ")
                stuck = None
            now = s.read_all(bus, query)
            _move_once(bus, {m: target[m] - now[m] for m in target}, allow_untrusted, verbose, label, check_wrist, cap)
            return time.time() - t_start
        except MoveError as e:
            if e.motor is None:
                raise
            if tries >= STALL_RETRIES:
                raise MoveError(f"{e} ({STALL_RETRIES} retries used)", e.motor, e.last) from e
            now = s.read_all(bus, query)
            for m, v in e.last.items():
                if abs(now[m] - v) > JUMP_DEG * s.cpd(m):
                    raise MoveError(f"{m.upper()} jumped from raw {v} to {now[m]} after a stall "
                                    "(driver reset?): not retrying, re-home") from e
            tries += 1
            stuck = e.motor


def _move_once(bus, deltas, allow_untrusted=False, verbose=True, label="", check_wrist=True, cap=None):
    deltas = {m: int(round(d)) for m, d in deltas.items() if abs(d) >= 20}
    if not deltas:
        return None
    raw0, _ = s.guard_move(bus, query, deltas, allow_untrusted=allow_untrusted)
    trusted = not allow_untrusted
    speeds, t_exp = plan_speeds(deltas)
    if cap:
        speeds = {m: min(v, cap) for m, v in speeds.items()}
        t_exp = max(durations(deltas, speeds).values())
    x_deg = abs(deltas.get("x", 0)) / s.cpd("x")
    if not cap and x_deg >= X_FAST_MIN_DEG and speeds["x"] < X_FAST_SPEED:
        # Slow X makes the arm sway (owner's video 2026-12-22: ~3 Hz at speed 7, clean
        # at 30). On a long swing run X at X_FAST_SPEED and let it finish early, if
        # that path (each motor at its own speed) is still safe.
        fast = dict(speeds, x=X_FAST_SPEED)
        try:
            if trusted:
                s.model().check_configs(timed_path(raw0, deltas, fast))
            speeds = fast
            t_exp = max(durations(deltas, speeds).values())
            if verbose:
                print(f"{label}X at speed {X_FAST_SPEED} (finishes early) to avoid slow-X sway", flush=True)
        except s.Unsafe as e:
            if verbose:
                print(f"{label}X kept in step (fast X path not safe: {e})", flush=True)
    T = durations(deltas, speeds)
    if trusted:
        s.model().check_configs(timed_path(raw0, deltas, speeds))
    mot = {}
    for m, d in deltas.items():
        cid, _gear, board, cw, remap, _mx = JOINTS[m]
        direction = s.RAW_RISING[m] if d > 0 else ("cw" if s.RAW_RISING[m] == "ccw" else "ccw")
        mot[m] = dict(id=cid, mask=io_mask(board, remap), dirb=cw if direction == "cw" else cw ^ 0x80,
                      pulses=max(1, round(abs(d) * USTEP_REV / s.CPR)), d=d, p0=raw0[m],
                      hist=[], done=False, last=raw0[m], seen=time.time())
    io_ids = {mm["id"]: mm["mask"] for mm in mot.values()}
    # C's input is the once-a-turn roll sensor: a homing mark, not a stop, and moves pass it.
    # C's driver must not act on it either: EndLimit off, set with 0x90 on 2026-12-23.
    io_ids.pop(0x06, None)
    if {"b", "c"} & set(mot):
        io_ids[0x05] = IDLE                      # both wrist tilt sensors report on B
    if verbose:
        print(f"{label}moving together: " + ", ".join(
            f"{m} {d * 360 / s.CPR / s.GEAR[m]:+.2f} deg @ speed {speeds[m]}"
            for m, d in deltas.items()) + f"  (~{t_exp:.1f}s)", flush=True)
    for i, mk in io_ids.items():
        v = _query(bus, i, 0x34, 0.25)
        if v is not None and (v & mk) != mk:
            raise s.Unsafe(f"0x{i:02X} starts with an endstop input low (io=0x{v:02X}); move it off first")

    stopped = {"why": None, "motor": None, "commanded": False}

    def stop_all(why, motor=None):
        for _ in range(2):
            for mm in mot.values():
                _send(bus, mm["id"], [0xF7])
            time.sleep(0.02)
        stopped["why"], stopped["motor"] = why, motor

    old = signal.getsignal(signal.SIGINT)

    def on_sig(*_):
        stop_all("Ctrl-C")
        raise KeyboardInterrupt

    def outside_stop():
        if _outside_stop & {mm["id"] for mm in mot.values()}:
            stop_all("stopped by another program (0xF7 seen on the bus)")
            stopped["commanded"] = True
        return stopped["commanded"]

    if outside_stop():
        raise MoveError(stopped["why"], commanded=True)
    signal.signal(signal.SIGINT, on_sig)
    try:
        for mm in mot.values():
            _send(bus, mm["id"], [0xF3, 1])
        time.sleep(0.25)
        for m, mm in mot.items():
            sp, p = speeds[m], mm["pulses"]
            _send(bus, mm["id"], [0xFD, mm["dirb"] | ((sp >> 8) & 0x0F), sp & 0xFF, ACCEL,
                                  (p >> 16) & 0xFF, (p >> 8) & 0xFF, p & 0xFF])
        t0 = time.time()
        n = 0
        wrist = trusted and check_wrist and {"b", "c"} <= set(mot)
        roll_was = _roll(raw0["b"], raw0["c"])
        on_was, edges = None, []
        while stopped["why"] is None:
            now = time.time()
            for m, mm in mot.items():
                v = _query(bus, mm["id"], 0x31)
                if outside_stop():
                    break
                if v is None:
                    if now - mm["seen"] > 1.0:
                        stop_all(f"{m.upper()} stopped answering")
                    continue
                mm["seen"], mm["last"] = now, v
                mm["hist"].append((now, v))
                if abs(v - mm["p0"]) >= abs(mm["d"]) - DONE_TOL[m]:
                    mm["done"] = True
                h = mm["hist"]
                # Settled close to the target: arrived (the driver stopped a little short).
                if not mm["done"] and abs(mm["p0"] + mm["d"] - v) <= NEAR[m]:
                    k2 = len(h) - 1
                    while k2 > 0 and now - h[k2][0] < 0.3:
                        k2 -= 1
                    if now - h[k2][0] >= 0.3 and abs(v - h[k2][1]) < 10:
                        mm["done"] = True
                k = len(h) - 1
                while k > 0 and now - h[k][0] < 2.0:
                    k -= 1
                if (not mm["done"] and now - t0 > 2.5 and now - h[k][0] >= 2.0
                        and abs(v - h[k][1]) < 50):
                    rem = mm["p0"] + mm["d"] - v
                    if not mm.get("resent") and abs(rem) <= abs(mm["d"]) + NEAR[m]:
                        # Sat still short of its target (stopped short, or ignored a command
                        # while finishing the last one; X, 2026-12-22): send the rest once.
                        cid, _g, _b, cw, _r, _mx = JOINTS[m]
                        dr = s.RAW_RISING[m] if rem > 0 else ("cw" if s.RAW_RISING[m] == "ccw" else "ccw")
                        sp, pu = speeds[m], max(1, round(abs(rem) * USTEP_REV / s.CPR))
                        _send(bus, cid, [0xFD, (cw if dr == "cw" else cw ^ 0x80) | ((sp >> 8) & 0x0F),
                                         sp & 0xFF, ACCEL, (pu >> 16) & 0xFF, (pu >> 8) & 0xFF, pu & 0xFF])
                        print(f"\n{label}{m.upper()} sat {rem:+d} counts short; re-sent the rest", flush=True)
                        mm["resent"] = True
                        mm["hist"] = [(now, v)]
                        continue
                    stop_all(f"{m.upper()} stalled at raw {v}", m)
            if stopped["why"]:
                break
            if wrist:
                v = _query(bus, 0x06, 0x34)
                roll = _roll(mot["b"]["last"], mot["c"]["last"])
                if v is not None:
                    on = (v & IDLE) != IDLE
                    if on_was is not None and on != on_was:
                        edges.append(((roll + roll_was) / 2, on))
                    on_was, roll_was = on, roll
            for m, mm in mot.items():
                if mm["done"]:
                    continue
                planned = abs(mm["d"]) * min(1.0, (now - t0) / T[m])
                behind = (planned - abs(mm["last"] - mm["p0"])) / s.cpd(m)
                if behind > BEHIND_DEG[m]:
                    stop_all(f"{m.upper()} is {behind:.1f} deg behind its plan (bind, catch or slip)", m)
                    break
            if trusted:
                live = dict(raw0)
                live.update({m: mm["last"] for m, mm in mot.items()})
                why = s.live_limit_problem(live, raw0)
                if why:
                    stop_all(f"soft limit: {why}")
            if n % 3 == 0 and stopped["why"] is None:
                for i, mk in io_ids.items():
                    v = _query(bus, i, 0x34)
                    if v is not None and (v & mk) != mk:
                        stop_all(f"endstop on 0x{i:02X} (io=0x{v:02X})")
                        break
            if all(mm["done"] for mm in mot.values()):
                time.sleep(0.3)
                break
            if now - t0 > t_exp + 15:
                stop_all("took too long")
            n += 1
        elapsed = time.time() - t0
    finally:
        signal.signal(signal.SIGINT, old)
        for m, mm in mot.items():
            if m not in HOLD:
                _send(bus, mm["id"], [0xF3, 0])
        if trusted:
            s.after_move(bus, query, f"motion.move_together {label.strip()}", True)
    fin = {m: _query(bus, mm["id"], 0x31, 0.25) for m, mm in mot.items()}
    if verbose:
        print(f"{label}" + ("STOPPED: " + stopped["why"] if stopped["why"] else f"arrived in {elapsed:.1f}s")
              + "  |  " + ", ".join(f"{m} off by {((fin[m] or 0) - (mm['p0'] + mm['d'])) * 360 / s.CPR / s.GEAR[m]:+.3f} motor-deg"
                                    for m, mm in mot.items()), flush=True)
    if stopped["why"]:
        raise MoveError(stopped["why"], stopped["motor"], {m: mm["last"] for m, mm in mot.items()},
                        stopped["commanded"])
    if wrist:
        text, problem, off = wrist_check(_roll(raw0["b"], raw0["c"]), _roll(mot["b"]["last"], mot["c"]["last"]), edges, bool(cap))
        if text:
            print(f"{label}{text}", flush=True)
        if off is not None:
            s.set_roll_trim(s.roll_trim + off)
            _zeroed[0] += 1
        if problem:                      # the move itself is finished: stop before the next one
            raise MoveError(problem)
    return elapsed


def deltas_for(q_from, q_to):
    """URDF-degree change -> signed raw counts per motor (roll and tilt via B/C)."""
    d = {}
    for k in ("x", "y", "z", "a"):
        dq = q_to[k] - q_from[k]
        if abs(dq) > 1e-6:
            d[k] = s.SIGN[k] * dq * s.cpd(k)
    dt = (q_to["tilt"] - q_from["tilt"]) / s.TILT_PER_SCALE_DEG * s.cpd("b") / s.SIGN["tilt"]
    dr = (q_to["roll"] - q_from["roll"]) / s.ROLL_PER_SCALE_DEG * s.cpd("b") / s.SIGN["roll"]
    # tilt = (b - c)/2, roll = (b + c)/2  (in counts, before signs and ratios)
    db, dc = dr + dt, dr - dt
    if abs(db) > 1e-6:
        d["b"] = db
    if abs(dc) > 1e-6:
        d["c"] = dc
    return d


def main():
    args = sys.argv[1:]
    if len(args) < 2 or len(args) % 2:
        sys.exit(__doc__)
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        raw = s.read_all(bus, query)
        q0 = s.raw_to_q(raw)
        q1 = dict(q0)
        for k, v in zip(args[::2], args[1::2]):
            if k not in q1:
                sys.exit(f"unknown joint {k}; use x y z a tilt roll")
            q1[k] += float(v)
        try:
            move_together(bus, deltas_for(q0, q1))
        except s.Unsafe as e:
            sys.exit(f"*** REFUSED by arm_safety: {e}")
        except MoveError as e:
            sys.exit(f"*** STOPPED: {e}")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
