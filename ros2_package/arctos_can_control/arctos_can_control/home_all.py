#!/usr/bin/env python3
"""Home every joint to the zero pose chosen on 2026-12-21, after a power-up.

    python3 home_all.py                  # all joints, asks before each one
    python3 home_all.py --only x y       # just X and Y
    python3 home_all.py --dry-run        # print the plan, move nothing

The encoders reset to 0 at every power-up, wherever the arm happens to be, so the
zeros set by hand that evening are gone after a power cycle. This script repeats
them: for each joint it creeps onto that joint's endstop from the same side as
when the zero was chosen, measures where the sensor trips, moves a fixed number
of encoder counts from that trip to the chosen pose, and sets the zero there
(0x92, SET_AXIS_ZERO). The offsets are in counts, measured that evening
(Engineering Log, 2026-12-21 calibration section).

Zero pose (the URDF's all-zero pose, base frame +x toward X's motor):
    X  arm facing +x        Y  upper arm vertical      Z  forearm horizontal
    A  chosen forearm roll  wrist in line with the forearm, gripper roll on C's sensor

Order: X, Y, Z, A, then the wrist (B and C together). Each joint asks first
unless --yes is given; answer anything but "y" to skip it.

Safety, all on:
  * 0xF7 to every joint on any abort, Ctrl-C or SIGTERM, then coils off.
  * Stall: under 50 counts of progress in 2 s while a move is running. The motor is
    backed off 1 deg and tried again, up to 3 times a move; then the run aborts.
  * A 0xF7 sent by another program ends the run. It is never retried.
  * Any abort that nobody asked for is reported through notify.py.
  * A search that reaches its cap without tripping its sensor aborts the run
    rather than zeroing in the wrong place.
  * Wrist moves drive B and C together and stop both if their progress differs
    by more than 1 joint degree (one motor alone rolls or tilts the wrist).
    C has an intermittent catch driving CW; this guard trips on it, and the
    motor that lags is backed off and retried like any stall.
  * Every joint is polled for a reply on every loop; a joint that goes silent
    (driver reset or supply cut) aborts the run.

What it cannot see: the encoders are on the motors, so a slipping gear or belt
is invisible. Y's gears slip above speed 25, and the wrist belts skipped teeth
when they were loose. Watch the first runs.
"""
import argparse
import signal
import sys
import time

import can

from joint_move import JOINTS
import arm_safety as safety
import notify

DEBUG = True
CPR = 16384          # encoder counts per motor turn
USTEP_REV = 3200     # pulses per motor turn (16 microsteps)

# --- the recipes (counts on each joint's own encoder) -------------------------
# X: CCW approach (raw counts rise), trip, back off CW until clear, then CW to
#    trip - 17236 (28.05 deg).
# Y: CW approach (raw rises), trip on IN_1, back off CCW until clear, then CCW to
#    trip - 304250 (44.57 deg).
# Z: CW approach (raw falls), trip on IN_1, back off CCW until clear, then CCW to
#    trip + 582571 (85.34 deg).
# A: CW approach (new label: clockwise seen from A's motor toward the end
#    effector; raw falls), trip, carry on CW through the sensor to trip - 200974
#    (92.0 deg). A's driver lets it pass its own sensor.
# Wrist tilt: C cw + B cw until B's Dir input (bit 1) trips, then C ccw + B ccw to
#    C trip + 141436, B trip - 141247 (45.8 deg).
# Wrist roll: from there, C ccw + B cw at speed 10 until C's roll input trips;
#    zero both B and C at the trip; park 5 deg off it (C cw + B ccw).
X_OFF, Y_OFF, Z_OFF, A_OFF = 17236, 304250, 582571, 204244  # A: set by eye 2026-12-22 pm after the magnets were moved (93.5 deg)
TILT_C_OFF, TILT_B_OFF = 141436, -141247
TILT_DIR_SCALE_DEG = 45.8          # tilt zero to B's Dir trip, paired scale degrees
# Where each sensor trips, in raw counts from that joint's zero (for --near):
# X: zero = trip - X_OFF; Y: zero = trip - Y_OFF; Z: zero = trip + Z_OFF;
# A: the CCW approach meets the sensor's near edge, ~6.4 deg before the CW edge (A_OFF).
ROLL_PARK_DEG = 5.0
LAG_LIMIT_DEG = 1.0

IDLE = 0b11
ALL_IDS = (0x01, 0x02, 0x03, 0x04, 0x05, 0x06)


class Abort(Exception):
    """who: CAN ID of the motor that stalled, if backing it off and retrying makes sense.
    last: {id: raw} at the stop. commanded: someone sent a stop, so no retry or notice."""

    def __init__(self, why, who=None, last=None, commanded=False):
        super().__init__(why)
        self.who, self.last, self.commanded = who, last or {}, commanded


BACKOFF_DEG = 1.0        # motor-scale degrees, opposite the direction of travel
STALL_RETRIES = 3        # per move
JUMP_DEG = 2.0           # position changed more than this since the stall: driver reset
outside_stop = set()     # IDs another program has sent 0xF7 to (our own are not echoed to us)


ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("--no-record", action="store_true",
                help="do not record positions at the end (home_fast.py records once all are done)")
ap.add_argument("--only", nargs="+", choices=["x", "y", "z", "a", "wrist"],
                help="home only these (default: all, in order)")
ap.add_argument("--yes", action="store_true", help="do not ask before each joint")
ap.add_argument("--dry-run", action="store_true", help="print the plan and exit")
ap.add_argument("--near", action="store_true",
                help="the arm sits at the zeros of the last homing (X, Y, Z, A zeroed there): "
                     "go fast to 8 deg before each sensor, then creep as usual")
args = ap.parse_args()

ORDER = ["x", "y", "z", "a", "wrist"]
todo = [j for j in ORDER if args.only is None or j in args.only]

if args.dry_run:
    print("Plan (nothing will move):")
    plan = {
        "x": "creep CCW (speed 5) to the sensor, back off CW until clear, CW to trip-17236 counts, zero",
        "y": "creep CW (speed 10) to IN_1, back off CCW until clear, CCW to trip-304250 counts, zero",
        "z": "creep CW (speed 10) to IN_1, back off CCW until clear, CCW to trip+582571 counts, zero",
        "a": "CCW to the sensor and through it, +3 deg, creep CW (speed 10) back to its edge, CW to trip-199875 counts, zero",
        "wrist": "tilt C cw+B cw (speed 15) to B's Dir, back to C+141436/B-141247, "
                 "roll C ccw+B cw (speed 10) to C's sensor, zero B and C, park 5 deg off, tilt down to level",
    }
    for j in todo:
        print(f"  {j:5s}: {plan[j]}")
    sys.exit(0)

bus = can.interface.Bus(channel="can0", interface="socketcan")


def send(i, d):
    bus.send(can.Message(arbitration_id=i, data=d + [(i + sum(d)) & 0xFF], is_extended_id=False))


def note_stop(r):
    if len(r.data) == 2 and r.data[0] == 0xF7:       # 2 bytes: a command, not a driver's reply
        outside_stop.add(r.arbitration_id)


def query(i, op, timeout=0.05):
    while (r := bus.recv(0.0)) is not None:
        note_stop(r)
    send(i, [op])
    end = time.time() + timeout
    while time.time() < end:
        r = bus.recv(max(0.0, end - time.time()))
        if r is not None:
            note_stop(r)
        # Only real replies: 8 bytes (position) or 3 (status). Another program's query
        # to the same ID (e.g. the RViz mirror's 2-byte "31 32") is echoed to every
        # socket on can0 and must not be read as an answer (X "stalled at raw 50").
        if r is not None and r.arbitration_id == i and r.data[0] == op:
            if len(r.data) == 8:
                return int.from_bytes(r.data[1:7], "big", signed=True)
            if len(r.data) == 3:
                return r.data[1]
    return None


def pos(i):
    p = None
    for _ in range(3):              # one lost reply is not a dead driver
        p = query(i, 0x31, 0.25)
        if p is not None:
            break
    if p is None:
        raise Abort(f"0x{i:02X} did not answer a position query")
    return p


def io(i):
    v = query(i, 0x34, 0.25)
    if v is None:
        raise Abort(f"0x{i:02X} did not answer an IO query")
    return v & IDLE


def stop_all(ids=None):
    for _ in range(2):
        for i in (ALL_IDS if ids is None else ids):
            send(i, [0xF7])
        time.sleep(0.03)


def coils(ids, on):
    for i in ids:
        send(i, [0xF3, 1 if on else 0])


def on_signal(*_):
    stop_all()
    coils(ALL_IDS, False)
    print("\n*** stopped by signal: 0xF7 and coils off sent to all joints", flush=True)
    sys.exit(1)


signal.signal(signal.SIGINT, on_signal)
signal.signal(signal.SIGTERM, on_signal)


def info(name):
    cid, gear, _board, cw, _remap, _maxs = JOINTS[name]
    return cid, gear, cw


def start_move(cid, dirbyte, speed, pulses):
    pulses = max(1, min(int(round(pulses)), 0xFFFFFF))
    send(cid, [0xFD, dirbyte | ((speed >> 8) & 0x0F), speed & 0xFF, 2,
               (pulses >> 16) & 0xFF, (pulses >> 8) & 0xFF, pulses & 0xFF])


STOPPED_OUTSIDE = "stopped by another program (0xF7 seen on the bus)"


def run(moves, stop_when=None, label=""):
    """Run one or two simultaneous moves to completion.

    moves: list of dict(id, gear, dirbyte, speed, counts) -- counts is the
    distance to travel (positive). stop_when(ios) -> reason or None, checked on
    every IO poll; ios maps CAN ID -> masked IO byte for every ID listed in
    moves plus 0x05 (the wrist sensors) when a wrist motor moves.
    Returns (reason or None, {id: final raw}).
    """
    ids = [m["id"] for m in moves]
    io_ids = sorted(set(ids) | ({0x05} if set(ids) & {0x05, 0x06} else set()))
    p0 = {m["id"]: pos(m["id"]) for m in moves}
    if outside_stop & set(ids):
        raise Abort(f"{label}: {STOPPED_OUTSIDE}", commanded=True)
    coils(ids, True)
    time.sleep(0.3)
    for m in moves:
        start_move(m["id"], m["dirbyte"], m["speed"], m["counts"] * USTEP_REV / CPR)
    t0 = time.time()
    hist = {i: [(t0, p0[i])] for i in ids}
    last_seen = {i: t0 for i in ALL_IDS}
    expect_s = max(m["counts"] / CPR / m["speed"] * 60 for m in moves)
    reason = who = None
    n = 0
    while reason is None:
        now = time.time()
        done = True
        prog = []
        for m in moves:
            i = m["id"]
            p = query(i, 0x31)
            if p is None:
                done = False      # a late reply is not an arrival (Z stopped 20 deg early, 2026-12-24)
                if now - last_seen[i] > 1.0:
                    reason = f"0x{i:02X} silent for over 1 s (driver reset or supply cut?)"
                continue
            last_seen[i] = now
            hist[i].append((now, p))
            while len(hist[i]) > 1 and now - hist[i][1][0] >= 2.0:
                hist[i].pop(0)      # keep the newest sample over 2 s old, and those after it
            moved = abs(p - p0[i])
            prog.append(moved * 360 / CPR / m["gear"])
            if moved < m["counts"] - 30:
                done = False
                t_old, p_old = hist[i][0]
                if now - t0 > 3.0 and now - t_old >= 2.0 and abs(p - p_old) < 50:
                    reason, who = f"0x{i:02X} stalled at raw {p}", i
        if outside_stop & set(ids):
            reason, who = STOPPED_OUTSIDE, None
        if reason:
            break
        if len(moves) == 2 and len(prog) == 2 and abs(prog[0] - prog[1]) > LAG_LIMIT_DEG:
            reason = (f"LAG: 0x{ids[0]:02X} {prog[0]:.2f} vs 0x{ids[1]:02X} {prog[1]:.2f} deg "
                      f"(C's CW catch?)")
            who = ids[0] if prog[0] < prog[1] else ids[1]
            break
        if stop_when is not None and n % 2 == 0:
            ios = {}
            for i in io_ids:
                v = query(i, 0x34)
                if v is not None:
                    ios[i] = v & IDLE
            r = stop_when(ios)
            if r:
                stop_all(ids)            # only this move's motors (home_fast runs joints side by side)
                time.sleep(0.2)
                coils(ids, False)
                return r, {i: pos(i) for i in ids}
        if n % 20 == 0:
            for i in ALL_IDS:
                if i not in ids and query(i, 0x31) is not None:
                    last_seen[i] = now
                elif i not in ids and now - last_seen[i] > 2.0:
                    reason = f"0x{i:02X} stopped answering"
        if done:
            if DEBUG:
                print(f"  [debug] {label} move done: " + ", ".join(
                    f"0x{i:02X} moved {abs(hist[i][-1][1] - p0[i])} of {m['counts']:.0f} counts, "
                    f"last reads {[h[1] for h in hist[i][-4:]]}" for m in moves for i in [m['id']]), flush=True)
            time.sleep(0.4)
            coils(ids, False)
            return None, {i: pos(i) for i in ids}
        if now - t0 > expect_s + 20:
            reason = "timeout"
        n += 1
    # A stall may be retried, so stop only this move's motors (home_fast runs joints side by
    # side). Anything else ends the run: stop every joint.
    stop_all(ids if who else None)
    coils(ids, False)
    raise Abort(f"{label}: {reason}", who, {i: hist[i][-1][1] for i in ids}, reason == STOPPED_OUTSIDE)


def deg_counts(gear, deg):
    return deg * gear / 360 * CPR


def opposite(direction):
    return "ccw" if direction == "cw" else "cw"


def check_retry(e, tries):
    """Re-raise the abort e unless it is a stall that may be retried."""
    if e.who is None:
        raise e
    if tries >= STALL_RETRIES:
        raise Abort(f"{e} ({STALL_RETRIES} retries used)", e.who, e.last) from e
    for i, p in e.last.items():
        gear = next(j[1] for j in JOINTS.values() if j[0] == i)
        if abs(pos(i) - p) > deg_counts(gear, JUMP_DEG):
            raise Abort(f"0x{i:02X} jumped from raw {p} to {pos(i)} after a stall (driver reset?)") from e


def single(name, direction, counts, speed, stop_when=None, label=""):
    """One joint. If it stalls, back it off a little and try again, up to STALL_RETRIES times."""
    cid, gear, _cw = info(name)
    sgn = 1 if direction == RAW_RISING[name] else -1
    p0 = pos(cid)
    tries = 0
    while True:
        try:
            if tries:
                print(f"  {label}: stalled (retry {tries} of {STALL_RETRIES}): backing off {BACKOFF_DEG} deg, "
                      "then trying again", flush=True)
                single_once(name, opposite(direction), deg_counts(gear, BACKOFF_DEG), speed, None, label + " back")
            return single_once(name, direction, counts - (pos(cid) - p0) * sgn, speed, stop_when, label)
        except Abort as e:
            check_retry(e, tries)
            tries += 1


def single_once(name, direction, counts, speed, stop_when=None, label=""):
    cid, gear, cw = info(name)
    d = cw if direction == "cw" else cw ^ 0x80
    return run([dict(id=cid, gear=gear, dirbyte=d, speed=speed, counts=counts)], stop_when, label)


def tripped(cid):
    return lambda ios: f"trip io=0x{ios[cid]:02X}" if cid in ios and ios[cid] != IDLE else None


# Expected trip raw, in the frame of the last homing's zeros (from the offsets above).
NEAR_MARGIN_DEG = {"x": 8.0, "y": 4.0, "z": 4.0, "a": 8.0}   # Y, Z: 150:1, slow creeps
FAST = {"x": 30, "y": 25, "z": 40, "a": 40}   # on the way to the sensor only: a slip there does not move the zero


def premove(name, approach, expect):
    """--near: fast to NEAR_MARGIN_DEG short of where the sensor is expected."""
    if not args.near:
        return
    cid, gear, _ = info(name)
    sgn = 1 if approach == RAW_RISING[name] else -1
    margin = NEAR_MARGIN_DEG[name]
    target = expect - sgn * deg_counts(gear, margin)
    p0 = pos(cid)
    travel = (target - p0) * sgn
    if travel < deg_counts(gear, 1.0):
        return
    print(f"  {name.upper()}: fast to {margin:.0f} deg short of the sensor (raw {p0} -> {target:.0f})", flush=True)
    try:
        r, _ = single(name, approach, travel, FAST[name], tripped(cid), name.upper() + " fast")
    except Abort as e:
        # Ending a little short of a fast move's end is fine: the creep follows.
        # (Y, 2026-12-22: "stalled" 7 counts from the target.)
        now = pos(cid)
        if "stalled" not in str(e) or now is None or abs(now - target) > deg_counts(gear, 0.2):
            raise
        print(f"  {name.upper()}: fast move ended at raw {now}, {abs(now - target):.0f} counts from "
              f"its target; carrying on", flush=True)
        r = None
    if r:
        print(f"  {name.upper()}: sensor came early ({r}); the slow approach redoes it", flush=True)


def cleared(cid):
    return lambda ios: "clear" if ios.get(cid) == IDLE else None


def set_zero(ids):
    for i in ids:
        while bus.recv(0.0) is not None:
            pass
        send(i, [0x92])
        end = time.time() + 0.5
        ok = False
        while time.time() < end:
            r = bus.recv(0.05)
            if r is not None and r.arbitration_id == i and r.data[0] == 0x92:
                ok = len(r.data) > 1 and r.data[1] == 1
                break
        time.sleep(0.1)
        p = pos(i)
        if not ok or abs(p) > 50:  # coils are off; a joint can settle a few counts
            raise Abort(f"0x{i:02X}: SET_AXIS_ZERO not confirmed (ok={ok}, raw now {p})")


def goto_raw(name, target, speed, label):
    cid, gear, cw = info(name)
    now = pos(cid)
    delta = target - now
    if abs(delta) < 10:
        return now
    # Which way is "raw rising" for this joint: established per joint in its recipe.
    rising_dir = RAW_RISING[name]
    direction = rising_dir if delta > 0 else ("ccw" if rising_dir == "cw" else "cw")
    _r, fin = single(name, direction, abs(delta), speed, label=label)
    return fin[cid]


# Raw count direction per joint (from the 2026-12-21 runs).
RAW_RISING = {"x": "ccw", "y": "cw", "z": "ccw", "a": "ccw", "b": "cw", "c": "ccw"}


def home_simple(name, approach, back, off_sign, off, speed, move_speed, search_deg, bit):
    """bit: the IO bit (after masking) that goes low on the home sensor."""
    cid, gear, _ = info(name)
    label = name.upper()
    premove(name, approach, EXPECT[name])
    start = io(cid)
    if start != IDLE and not (start & bit) and back is not None:
        # Resting on its own home sensor: back off until clear, 5 deg more, then approach.
        print(f"  {label}: starting on its home sensor (io=0x{start:02X}); backing off {back.upper()}")
        r, _ = single(name, back, deg_counts(gear, 30), speed, cleared(cid), label)
        if r is None:
            raise Abort(f"{label}: sensor did not clear within 30 deg")
        single(name, back, deg_counts(gear, 5), move_speed, None, label)
    if io(cid) != IDLE:
        raise Abort(f"{label}: starting on a sensor (io=0x{io(cid):02X}). Move it off by hand or "
                    f"with joint_move.py first -- which way is clear depends on which sensor it is")
    r, fin = single(name, approach, deg_counts(gear, search_deg), speed, tripped(cid), label)
    if r is None:
        raise Abort(f"{label}: no sensor within {search_deg} deg -- not zeroing")
    # Judge the sensor by the reading that stopped the move: right at a sensor's edge
    # a fresh read after stopping can flicker back to idle (seen on X, 2026-12-22).
    got = int(r.split("io=0x")[1][:2], 16)
    if got & bit:
        raise Abort(f"{label}: a different sensor tripped (io=0x{got:02X}, expected bit 0x{bit:02X} low)"
                    f" -- not zeroing")
    trip = fin[cid]
    print(f"  {label}: tripped at raw {trip}")
    if back is not None:
        r, _ = single(name, back, deg_counts(gear, 30), speed, cleared(cid), label)
        if r is None:
            raise Abort(f"{label}: sensor did not clear within 30 deg")
    target = trip + off_sign * off
    fin = goto_raw(name, target, move_speed, label)
    print(f"  {label}: at raw {fin} (target {target}); zeroing")
    set_zero([cid])
    print(f"  {label}: homed")


def home_a():
    """A's zero is 92 deg CW past the sensor's CW-approach edge, so from anywhere near the
    zero the sensor is CCW. Go CCW to it and through it (it is ~6.4 deg wide; A's driver
    lets it pass), 3 deg more, then creep CW back onto the calibrated edge and on to the zero."""
    cid, gear, _ = info("a")
    premove("a", "ccw", EXPECT["a"])
    if io(cid) == IDLE:
        r, _ = single("a", "ccw", deg_counts(gear, 150), 10, tripped(cid), "A")
        if r is None:
            raise Abort("A: no sensor within 150 deg CCW -- not zeroing")
        print(f"  A: sensor reached going CCW ({r})")
    r, _ = single("a", "ccw", deg_counts(gear, 15), 10, cleared(cid), "A")
    if r is None:
        raise Abort("A: sensor did not clear within 15 deg CCW")
    single("a", "ccw", deg_counts(gear, 3), 10, None, "A")
    r, fin = single("a", "cw", deg_counts(gear, 15), 10, tripped(cid), "A")
    if r is None:
        raise Abort("A: sensor not found again within 15 deg CW -- not zeroing")
    got = int(r.split("io=0x")[1][:2], 16)
    if got & 0b10:
        raise Abort(f"A: a different sensor tripped (io=0x{got:02X}) -- not zeroing")
    trip = fin[cid]
    print(f"  A: CW edge at raw {trip}")
    target = trip - A_OFF
    fin = goto_raw("a", target, 30, "A")
    print(f"  A: at raw {fin} (target {target}); zeroing")
    set_zero([cid])
    print("  A: homed")


# C catches at one spot while the wrist tilts down (2026-12-24: at 8, 15 and 40). Slow and a
# bigger back-off got it past; 1 deg did not.
WRIST_BACKOFF_DEG, WRIST_TILT_SPEED = 4.0, 8


def home_wrist():
    b_id, b_gear, b_cw = info("b")
    c_id, c_gear, c_cw = info("c")

    def pair_once(c_dir, b_dir, cnt, speed, stop_when, label):
        return run([dict(id=c_id, gear=c_gear, dirbyte=c_cw if c_dir == "cw" else c_cw ^ 0x80,
                         speed=speed, counts=cnt),
                    dict(id=b_id, gear=b_gear, dirbyte=b_cw if b_dir == "cw" else b_cw ^ 0x80,
                         speed=speed, counts=cnt)], stop_when, label)

    def pair(c_dir, b_dir, deg, speed, stop_when, label):
        """A paired B/C move. If either motor stalls or lags, back it off, bring it alone
        level with the other, and carry on, up to STALL_RETRIES times."""
        cnt = deg_counts(b_gear, deg)
        ids, dirs = {"c": c_id, "b": b_id}, {"c": c_dir, "b": b_dir}
        p0 = {m: pos(i) for m, i in ids.items()}

        def progress(m):
            return (pos(ids[m]) - p0[m]) * (1 if dirs[m] == RAW_RISING[m] else -1)

        def where():
            return {i: pos(i) for i in ids.values()}

        tries, stuck = 0, None
        while True:
            try:
                if stuck:
                    other = "b" if stuck == "c" else "c"
                    print(f"  {label}: {stuck.upper()} stalled (retry {tries} of {STALL_RETRIES}): backing "
                          f"it off {WRIST_BACKOFF_DEG} deg, then it alone level with {other.upper()}", flush=True)
                    single_once(stuck, opposite(dirs[stuck]), deg_counts(b_gear, WRIST_BACKOFF_DEG), speed,
                                None, f"{label} {stuck.upper()} back")
                    gap = progress(other) - progress(stuck)
                    if gap > 20:
                        r, _ = single_once(stuck, dirs[stuck], gap, speed, stop_when,
                                           f"{label} {stuck.upper()} through")
                        if r:
                            return r, where()
                    stuck = None
                left = cnt - min(progress("b"), progress("c"))
                if left < 50:
                    return None, where()
                return pair_once(c_dir, b_dir, left, speed, stop_when, label)
            except Abort as e:
                check_retry(e, tries)
                tries += 1
                stuck = "c" if e.who == c_id else "b"

    # B's io byte: Dir low -> 0x01 (bit 1 cleared), En low -> 0x02 (bit 0 cleared).
    dir_trip = lambda ios: "Dir" if (ios.get(b_id, IDLE) & 0b10) == 0 else None
    en_trip = lambda ios: "En (wrong sensor)" if (ios.get(b_id, IDLE) & 0b01) == 0 else None
    roll_trip = lambda ios: "roll" if ios.get(c_id, IDLE) != IDLE else None

    if io(c_id) != IDLE:                     # resting on the roll sensor, as at the raw zeros
        pair("cw", "ccw", 8, 15, None, "wrist off the roll sensor")
    if io(b_id) != IDLE or io(c_id) != IDLE:
        raise Abort(f"wrist: starting on a sensor (B io=0x{io(b_id):02X}, C io=0x{io(c_id):02X}). "
                    "Move it off first with joint_pair_move.py (tilt: both the same way; roll: opposite)")

    def dir_or_wrong(ios):
        return en_trip(ios) or dir_trip(ios)

    if args.near:
        print("  wrist: fast to 8 deg (scale) short of the tilt sensor", flush=True)
        r, _ = pair("cw", "cw", TILT_DIR_SCALE_DEG - 8.0, WRIST_TILT_SPEED, dir_or_wrong, "wrist fast")
        if r:
            print(f"  wrist: sensor came early ({r}); backing off 10 deg", flush=True)
            pair("ccw", "ccw", 10, 15, None, "wrist back")
    # Scale degrees: 1 is ~2.8 real degrees of tilt. The two tilt sensors are 78.9 apart, so
    # going further than that means the sensor is not being read (2026-12-23).
    r, fin = pair("cw", "cw", 12 if args.near else 80, WRIST_TILT_SPEED, dir_or_wrong, "wrist tilt")
    if r != "Dir":
        raise Abort(f"wrist: tilt search ended with {r!r}, expected B's Dir -- not zeroing")
    print(f"  wrist: Dir tripped at C {fin[c_id]}, B {fin[b_id]}")
    c_t, b_t = fin[c_id] + TILT_C_OFF, fin[b_id] + TILT_B_OFF
    deg = abs(TILT_C_OFF) * 360 / CPR / c_gear
    pair("ccw", "ccw", deg, 30, None, "wrist to tilt zero")
    print(f"  wrist: at tilt zero (C {pos(c_id)} target {c_t}, B {pos(b_id)} target {b_t})")

    # Just above first, then back the other way: after a belt was tightened the sensor was 30 deg
    # back, and a full turn the usual way would have wound up the cable (2026-12-24).
    r = None
    if io(c_id) == IDLE:
        r, fin = pair("ccw", "cw", 20, 10, roll_trip, "wrist roll")
    if r != "roll":
        print("  wrist: roll sensor not just ahead: looking the other way", flush=True)
        if io(c_id) == IDLE:
            r, fin = pair("cw", "ccw", 156, 15, roll_trip, "wrist roll back")
            if r != "roll":
                raise Abort("wrist: no roll sensor within a turn either way -- not zeroing")
        r, _ = pair("cw", "ccw", 20, 15, lambda ios: "clear" if ios.get(c_id) == IDLE else None, "wrist roll past")
        if r != "clear":
            raise Abort("wrist: roll sensor did not clear")
        pair("cw", "ccw", 3, 15, None, "wrist roll past")
        r, fin = pair("ccw", "cw", 15, 10, roll_trip, "wrist roll")      # zero from the usual side
        if r != "roll":
            raise Abort("wrist: roll sensor not found again -- not zeroing")
    print(f"  wrist: roll sensor tripped at C {fin[c_id]}, B {fin[b_id]}; zeroing B and C")
    set_zero([b_id, c_id])
    safety.set_roll_trim(0.0)
    pair("cw", "ccw", ROLL_PARK_DEG, 20, None, "wrist park")
    # The raw tilt zero is 15 deg above level (arm_safety.TILT_OFFSET_DEG, owner 2026-12-22);
    # finish level: C cw + B cw is tilt down.
    level = safety.TILT_OFFSET_DEG / safety.TILT_PER_SCALE_DEG
    pair("cw", "cw", level, 20, None, "wrist level")
    print(f"  wrist: homed; parked {ROLL_PARK_DEG} deg off the roll sensor, tilted level")


EXPECT = {"x": X_OFF, "y": Y_OFF, "z": -Z_OFF, "a": A_OFF - int(6.4 * 48 / 360 * CPR)}

STEPS = {
    "x": lambda: home_simple("x", "ccw", "cw", -1, X_OFF, 5, 20, 360, 0b10),
    "y": lambda: home_simple("y", "cw", "ccw", -1, Y_OFF, 10, 15, 170, 0b01),  # 15: Y came back ~20 deg off at 25 (2026-12-23, slip suspected)
    "z": lambda: home_simple("z", "cw", "ccw", +1, Z_OFF, 10, 30, 135, 0b01),
    "a": home_a,
    "wrist": home_wrist,
}

def _q(_bus, i, op):
    return query(i, op, 0.25)


homed = []
try:
    for name in ALL_IDS:
        if query(name, 0x31, 0.25) is None:
            raise Abort(f"0x{name:02X} not answering -- is the supply on?")
    trusted_before = safety.trust_problem(safety.read_all(bus, _q)) is None
    print("NOTE: homing moves run WITHOUT arm_safety's collision checks (positions mean nothing "
          "until homed).\n      Before each joint, make sure the arm has room: e.g. upper arm "
          "roughly upright, wrist clear of the table.")
    for j in todo:
        if not args.yes:
            ans = input(f"Home {j.upper()}? Make sure it has room to move. [y/N] ").strip().lower()
            if ans != "y":
                print(f"  {j.upper()}: skipped")
                continue
        print(f"== {j.upper()}")
        STEPS[j]()
        homed.append(j)
    if homed:                    # lets the app's Trust Position tell a fresh zero from a power loss
        safety.note_homed(homed)
    if args.no_record:
        print("Done (not recording: home_fast.py records when every joint is done).")
    elif set(homed) == set(ORDER) or (homed and trusted_before):
        safety.record(safety.read_all(bus, _q), "home_all " + " ".join(homed))
        print("Done. Positions recorded as trusted; guarded moves are allowed. "
              "Zeros hold until the next power-off.")
    else:
        print("Done, but not every joint was homed this run and the earlier positions were not "
              "trusted, so guarded moves will still refuse. Home the rest, or check RViz and run "
              "arm_safety.py accept.")
except Abort as e:
    stop_all()
    coils(ALL_IDS, False)
    print(f"*** ABORT: {e}\n    0xF7 and coils off sent to all joints.", flush=True)
    if not e.commanded:
        notify.robot_cannot_move(f"homing stopped: {e}")
    sys.exit(1)
finally:
    bus.shutdown()
