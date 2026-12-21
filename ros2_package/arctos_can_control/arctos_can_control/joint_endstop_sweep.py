#!/usr/bin/env python3
"""Move one joint slowly while polling an endstop IO byte every loop; stop on any sensor.

Remapped 42D IO byte: bit 0 = En (IN_1), bit 1 = Dir (IN_2), active low, idle 0x03.

Default mode: refuses to start if either input is already triggered, and stops
(0xF7) the moment either one triggers. That is the rule for this arm: when a
magnet is sensed, motion stops.

--backoff: the opposite. Starts only while a sensor is triggered, and stops as
soon as both inputs read clear, or if another input triggers on the way.

--through: log every IO edge and keep going (only for mapping a sensor by hand).

--io-of: read the IO byte of another joint. Both wrist endstops are wired to B's
driver (0x05), so a C move that drives the wrist must use --io-of 0x05.

Also stops on: a stall (--stall seconds without 25 counts/s of progress), a
timeout, the moving joint going silent for >1 s, a --watch joint going silent or
moving >2000 counts, and Ctrl+C. Coils off on every exit.

    python3 joint_endstop_sweep.py --id 0x06 --gear 67.82 --cwbyte 0x80 --dir cw \\
        --deg 10 --speed 5 --stall 0.7 --io-of 0x05 --watch 0x05 --csv run.csv

Written 2026-12-21 during the A/B/C endstop session (Engineering Log, that date).
"""
import argparse
import csv
import time

import can

import arm_safety as safety
from joint_move import JOINTS

ap = argparse.ArgumentParser()
ap.add_argument("--id", type=lambda x: int(x, 0), required=True, help="CAN ID of the joint to move")
ap.add_argument("--gear", type=float, required=True)
ap.add_argument("--dir", choices=["cw", "ccw"], required=True)
ap.add_argument("--cwbyte", type=lambda x: int(x, 0), default=0x00,
                help="direction byte for cw (joint_move.JOINTS; C is 0x80)")
ap.add_argument("--deg", type=float, required=True, help="joint degrees")
ap.add_argument("--speed", type=int, default=5)
ap.add_argument("--csv", required=True)
mode = ap.add_mutually_exclusive_group()
mode.add_argument("--backoff", action="store_true",
                  help="start only on a triggered sensor; stop when both read clear")
mode.add_argument("--through", action="store_true", help="keep going past IO edges (log them)")
ap.add_argument("--io-of", type=lambda x: int(x, 0), default=None,
                help="read the endstop IO of this joint instead of the moving one")
ap.add_argument("--stall", type=float, default=2.0, help="stall window, s")
ap.add_argument("--watch", type=lambda x: int(x, 0), action="append", default=[],
                help="other joint id: abort if it stops answering or moves >2000 counts")
ap.add_argument("--unhomed", action="store_true",
                help="skip arm_safety's limit and collision checks. Sweeps onto endstops go "
                     "past the soft limits by design, so homing and calibration need this.")
a = ap.parse_args()

J = a.id
IOJ = a.io_of if a.io_of is not None else J
IDLE = 0b11
bus = can.interface.Bus(channel="can0", interface="socketcan")

# arm_safety: predict where this sweep goes, in the JOINTS table's cw/ccw terms.
_name = next(n for n, v in JOINTS.items() if v[0] == J)
_label = a.dir if a.cwbyte == JOINTS[_name][3] else ("ccw" if a.dir == "cw" else "cw")


def _q(_bus, i, op):
    return q(op, 0.25, i)


trusted = False


def send(d):
    bus.send(can.Message(arbitration_id=J, data=d + [(J + sum(d)) & 0xFF], is_extended_id=False))


def q(op, t=0.05, jid=None):
    jid = J if jid is None else jid
    while bus.recv(0) is not None:
        pass
    bus.send(can.Message(arbitration_id=jid, data=[op, (jid + op) & 0xFF], is_extended_id=False))
    end = time.time() + t
    while time.time() < end:
        r = bus.recv(max(0, end - time.time()))
        if r is not None and r.arbitration_id == jid and r.data[0] == op:
            return int.from_bytes(r.data[1:7], "big", signed=True) if len(r.data) == 8 else r.data[1]
    return None


def hx(v):
    return "none" if v is None else f"0x{v:02X}"


dirb = a.cwbyte if a.dir == "cw" else a.cwbyte ^ 0x80
cpd = a.gear * 16384 / 360
pulses = round(a.deg * a.gear / 360 * 3200)
tgt = pulses * 16384 / 3200
f = open(a.csv, "w", newline="")
w = csv.writer(f)
w.writerow(["t", "raw", "deg", "io"])
t0 = time.time()
edges = []
try:
    try:
        raw_start, _ = safety.guard_move(bus, _q, {_name: safety.signed_counts(_name, _label, a.deg)},
                                         allow_untrusted=a.unhomed)
    except safety.Unsafe as e:
        raise SystemExit(f"*** REFUSED by arm_safety: {e}")
    trusted = not a.unhomed
    if a.unhomed:
        print("*** --unhomed: NO limit, surface or self-collision checks. Watch the arm.", flush=True)
    p0 = q(0x31, 0.25)
    io0 = q(0x34, 0.25, IOJ)
    w0 = {j: q(0x31, 0.25, j) for j in a.watch}
    wmiss = {j: 0 for j in a.watch}
    print(f"start raw={p0} io={hx(io0)} (of 0x{IOJ:02X}) watch={w0}", flush=True)
    if p0 is None or io0 is None:
        raise SystemExit("*** REFUSED: no encoder or IO reply")
    if not a.backoff and not a.through and (io0 & IDLE) != IDLE:
        raise SystemExit(f"*** REFUSED: sensor already triggered (io={hx(io0)}); use --backoff")
    if a.backoff and (io0 & IDLE) == IDLE:
        raise SystemExit("*** REFUSED: --backoff but no sensor triggered")
    send([0xF3, 1])
    time.sleep(0.3)
    send([0xFD, dirb | ((a.speed >> 8) & 0x0F), a.speed & 0xFF, 2,
          (pulses >> 16) & 255, (pulses >> 8) & 255, pulses & 255])
    hist = []
    last = 0
    lastio = io0
    reason = None
    while True:
        now = time.time()
        p = q(0x31)
        io = q(0x34, 0.05, IOJ)
        if p is None:
            if now - (hist[-1][0] if hist else t0) > 1.0:
                reason = f"joint 0x{J:02X} silent >1 s (power loss/reset?)"
                send([0xF7]); time.sleep(0.05); send([0xF7])
                print(f"*** STOP: {reason}", flush=True)
                break
            continue
        d = (p - p0) / cpd
        w.writerow([f"{now - t0:.3f}", p, f"{d:.3f}", io])
        if io is not None and io != lastio:
            edges.append((d, p, lastio, io))
            print(f"  IO {hx(lastio)} -> {hx(io)} at {d:+.3f} deg (raw {p})", flush=True)
            if a.backoff:
                if (io & IDLE) == IDLE:
                    reason = "sensor cleared"
                elif (~io & IDLE) & (io0 & IDLE):
                    reason = f"another sensor triggered io={hx(io)}"
            elif not a.through and (io & IDLE) != IDLE:
                reason = f"sensor triggered io={hx(io)}"
            lastio = io
        for j in a.watch:
            v = q(0x31, 0.05, j)
            wmiss[j] = wmiss[j] + 1 if v is None else 0
            if wmiss[j] >= 3:
                reason = f"0x{j:02X} stopped answering"
            elif v is not None and w0[j] is not None and abs(v - w0[j]) > 2000:
                reason = f"0x{j:02X} moved {w0[j]} -> {v}"
        if trusted and reason is None:
            _live = dict(raw_start)
            _live[_name] = p
            _why = safety.live_limit_problem(_live, raw_start)
            if _why:
                reason = f"SOFT LIMIT: {_why}"
        hist.append((now, p))
        if reason is None and abs(p - p0) >= tgt - 30:
            print(f"done: {d:+.3f} deg in {now - t0:.1f}s", flush=True)
            break
        k = len(hist) - 1
        while k > 0 and now - hist[k][0] < a.stall:
            k -= 1
        if now - t0 > 1.5 and now - hist[k][0] >= a.stall and abs(p - hist[k][1]) < 25 * a.stall:
            reason = reason or "stall"
        if now - t0 > a.deg * a.gear / 360 / a.speed * 60 + 15:
            reason = reason or "timeout"
        if reason:
            send([0xF7]); time.sleep(0.05); send([0xF7])
            print(f"*** STOP: {reason} at {d:+.3f} deg (raw {p})", flush=True)
            break
        if now - last > 3:
            print(f"  {d:+7.2f} deg io={hx(lastio)}", flush=True)
            last = now
except KeyboardInterrupt:
    send([0xF7])
    print("*** STOP: Ctrl+C", flush=True)
finally:
    send([0xF7]); time.sleep(0.05); send([0xF3, 0]); f.close()
    time.sleep(0.2)
    print(f"end raw={q(0x31, 0.25)} io={hx(q(0x34, 0.25, IOJ))}; coils off; edges={len(edges)}", flush=True)
    if trusted:
        safety.after_move(bus, _q, f"joint_endstop_sweep {_name} {a.dir} {a.deg}", True)
    bus.shutdown()
