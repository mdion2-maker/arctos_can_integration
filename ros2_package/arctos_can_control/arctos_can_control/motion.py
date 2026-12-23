#!/usr/bin/env python3
"""Move several joints at once, in one process, with arm_safety's checks.

    from motion import move_together
    move_together(bus, {"y": -100000, "z": 20000, "b": 5000, "c": -5000})

Every motor gets a speed that makes it finish at the same moment as the slowest one,
so the joints move together along the straight-in-counts path that
arm_safety.check_path checks. Per-motor caps (SPEED_CAP) still apply: Y's 25 is
measured (its gears slip above it), so a long Y move sets the pace.

Stops every moving motor (0xF7) if:
  * a motor makes no progress for 2 s (stall, bind, C's CW catch);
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
from joint_move import JOINTS, io_mask

USTEP_REV = 3200
ACCEL = 2
SPEED_CAP = {"x": 40, "y": 25, "z": 40, "a": 40, "b": 40, "c": 40}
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


class MoveError(Exception):
    pass


def _send(bus, i, d):
    bus.send(can.Message(arbitration_id=i, data=d + [(i + sum(d)) & 0xFF], is_extended_id=False))


def _query(bus, i, op, timeout=0.05):
    while bus.recv(0.0) is not None:
        pass
    _send(bus, i, [op])
    end = time.time() + timeout
    while time.time() < end:
        r = bus.recv(max(0.0, end - time.time()))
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


# C's catch (a sticky spot it hits driving CW, 2026-11 onward): back C off and push
# through on its own, then finish the move. Owner, 2026-12-22: "back C off whenever
# there is a catch".
C_BACKOFF_DEG = 1.0      # motor-scale degrees, opposite C's direction of travel
C_CATCH_RETRIES = 3


def _is_c_catch(why):
    return why.startswith("C stalled") or why.startswith("C is ")


def move_together(bus, deltas, allow_untrusted=False, verbose=True, label=""):
    """deltas: {motor: signed raw counts}. Raises s.Unsafe before moving, MoveError on a stop.
    If C catches, backs C off, brings C alone level with the rest of the move, and
    finishes (up to C_CATCH_RETRIES catches in all)."""
    deltas = {m: int(round(d)) for m, d in deltas.items() if abs(d) >= 20}
    if not deltas:
        return None
    raw0 = s.read_all(bus, query)
    start = dict(raw0)
    target = {m: raw0[m] + d for m, d in deltas.items()}
    t_start = time.time()
    tries = 0

    def remaining():
        now = s.read_all(bus, query)
        return {m: int(round(target[m] - now[m])) for m in target
                if abs(target[m] - now[m]) >= 20}, now

    step = "move"
    while True:
        try:
            if step == "move":
                d, _now = remaining()
                if d:
                    _move_once(bus, d, allow_untrusted, verbose, label)
                return time.time() - t_start
            # Recovery: back C off, then C alone to where the rest of the move has got to.
            now = s.read_all(bus, query)
            dc = target["c"] - start["c"]
            others = [abs(now[m] - start[m]) / abs(target[m] - start[m])
                      for m in target if m != "c" and target[m] != start[m]]
            frac = min(1.0, max(others)) if others else 1.0
            c_match = start["c"] + dc * frac
            back = -int(round(C_BACKOFF_DEG * s.cpd("c"))) * (1 if dc > 0 else -1)
            if verbose:
                print(f"{label}C caught (catch {tries} of {C_CATCH_RETRIES} allowed): backing C off "
                      f"{C_BACKOFF_DEG} deg, then C alone to the rest of the move", flush=True)
            _move_once(bus, {"c": back}, allow_untrusted, verbose, label + "  C back: ")
            now = s.read_all(bus, query)
            _move_once(bus, {"c": c_match - now["c"]}, allow_untrusted, verbose, label + "  C through: ")
            step = "move"
        except MoveError as e:
            if "c" not in target or not _is_c_catch(str(e)) or tries >= C_CATCH_RETRIES:
                raise
            tries += 1
            step = "recover"


def _move_once(bus, deltas, allow_untrusted=False, verbose=True, label=""):
    deltas = {m: int(round(d)) for m, d in deltas.items() if abs(d) >= 20}
    if not deltas:
        return None
    raw0, _ = s.guard_move(bus, query, deltas, allow_untrusted=allow_untrusted)
    trusted = not allow_untrusted
    speeds, t_exp = plan_speeds(deltas)
    x_deg = abs(deltas.get("x", 0)) / s.cpd("x")
    if x_deg >= X_FAST_MIN_DEG and speeds["x"] < X_FAST_SPEED:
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
    if {"b", "c"} & set(mot):
        io_ids[0x05] = IDLE                      # both wrist tilt sensors report on B
    if verbose:
        print(f"{label}moving together: " + ", ".join(
            f"{m} {d * 360 / s.CPR / s.GEAR[m]:+.2f} deg @ speed {speeds[m]}"
            for m, d in deltas.items()) + f"  (~{t_exp:.1f}s)", flush=True)
    leaving_roll = False
    for i, mk in io_ids.items():
        v = _query(bus, i, 0x34, 0.25)
        if v is not None and (v & mk) != mk:
            if i == 0x06 and deltas.get("c", 0) < 0:
                # C's input is the once-a-turn roll sensor, not a stop. C cw backs off it
                # (its driver refuses ccw while on it): ignore it until it reads clear.
                leaving_roll = True
                continue
            raise s.Unsafe(f"0x{i:02X} starts with an endstop input low (io=0x{v:02X}); move it off first")

    stopped = {"why": None}

    def stop_all(why):
        for _ in range(2):
            for mm in mot.values():
                _send(bus, mm["id"], [0xF7])
            time.sleep(0.02)
        stopped["why"] = why

    old = signal.getsignal(signal.SIGINT)

    def on_sig(*_):
        stop_all("Ctrl-C")
        raise KeyboardInterrupt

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
        while stopped["why"] is None:
            now = time.time()
            for m, mm in mot.items():
                v = _query(bus, mm["id"], 0x31)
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
                    stop_all(f"{m.upper()} stalled at raw {v}")
            if stopped["why"]:
                break
            for m, mm in mot.items():
                if mm["done"]:
                    continue
                planned = abs(mm["d"]) * min(1.0, (now - t0) / T[m])
                behind = (planned - abs(mm["last"] - mm["p0"])) / s.cpd(m)
                if behind > BEHIND_DEG[m]:
                    stop_all(f"{m.upper()} is {behind:.1f} deg behind its plan (bind, catch or slip)")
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
                    if i == 0x06 and leaving_roll:
                        if v is not None and (v & mk) == mk:
                            leaving_roll = False       # clear: watch it again
                        continue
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
        raise MoveError(stopped["why"])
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
