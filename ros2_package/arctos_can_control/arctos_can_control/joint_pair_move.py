#!/usr/bin/env python3
"""Move two joints at once -- e.g. the B/C differential wrist -- with shared aborts.

    python3 joint_pair_move.py c cw 40 b ccw 40 --speed 25 --csv run.csv

Both bounded 0xFD moves are sent back to back, so they start within a few ms of
each other. Both joints are polled (0x31, and 0x34 every few cycles). If EITHER
joint trips an endstop, makes no progress for 2 s, or the run times out, 0xF7 goes
to BOTH, and likewise if their progress differs by more than --max-lag joint
degrees (default 1), so one joint never runs on alone. 0xF7 and coils-off are also sent to both on every exit path, Ctrl-C and
SIGTERM included.

Per-joint CAN ID, gear and clockwise byte come from joint_move.JOINTS. The
encoders are motor-side: this logs the motors, not the wrist output.
"""
import argparse, csv, signal, sys, time
import can

from joint_move import JOINTS, io_mask
import arm_safety as safety

CPR = 16384
USTEP_REV = 3200.0

ap = argparse.ArgumentParser()
ap.add_argument("j1", choices=sorted(JOINTS)); ap.add_argument("d1", choices=["cw", "ccw"]); ap.add_argument("deg1", type=float)
ap.add_argument("j2", choices=sorted(JOINTS)); ap.add_argument("d2", choices=["cw", "ccw"]); ap.add_argument("deg2", type=float)
ap.add_argument("--speed", type=int, default=25)
ap.add_argument("--accel", type=int, default=2)
ap.add_argument("--leave-coils", choices=["on", "off"], default="off")
ap.add_argument("--max-lag", type=float, default=1.0, metavar="DEG",
                help="stop both if their progress differs by more than this (joint deg)")
ap.add_argument("--csv", required=True)
ap.add_argument("--unhomed", action="store_true",
                help="skip arm_safety's limit and collision checks (homing/calibration only)")
a = ap.parse_args()

bus = can.interface.Bus(channel="can0", interface="socketcan")


def send(i, d):
    bus.send(can.Message(arbitration_id=i, data=d + [(i + sum(d)) & 0xFF], is_extended_id=False))


def query(i, op, timeout=0.05):
    while bus.recv(0.0) is not None:
        pass
    send(i, [op])
    end = time.time() + timeout
    while time.time() < end:
        r = bus.recv(max(0.0, end - time.time()))
        if r is not None and r.arbitration_id == i and r.data[0] == op:
            if len(r.data) == 3:
                return r.data[1]
            if len(r.data) == 8:
                return int.from_bytes(r.data[1:7], "big", signed=True)
    return None


joints = []
for name, d, deg in ((a.j1, a.d1, a.deg1), (a.j2, a.d2, a.deg2)):
    cid, gear, board, cw, remap, maxs = JOINTS[name]
    if cw is None:
        sys.exit(f"{name}: clockwise byte unconfirmed; refusing")
    if maxs is not None and a.speed > maxs:
        sys.exit(f"{name}: speed {a.speed} above its measured max {maxs}")
    pulses = round(deg * gear / 360.0 * USTEP_REV)
    joints.append(dict(name=name, id=cid, gear=gear, mask=io_mask(board, remap),
                       dirb=cw if d == "cw" else cw ^ 0x80, d=d, deg=deg, pulses=pulses,
                       target=pulses * CPR / USTEP_REV, hist=[], done=False))

stopped = False


def stop_all(reason):
    global stopped
    for j in joints:
        send(j["id"], [0xF7])
    time.sleep(0.03)
    for j in joints:
        send(j["id"], [0xF7])
    print(f"*** {reason} -- 0xF7 sent to both", flush=True)
    stopped = True


def on_signal(*_):
    stop_all("signal")
    sys.exit(1)


signal.signal(signal.SIGINT, on_signal)
signal.signal(signal.SIGTERM, on_signal)

def q3(_bus, i, op):
    return query(i, op, 0.25)


trusted = False
try:
    raw_start, _ = safety.guard_move(
        bus, q3, {j["name"]: safety.signed_counts(j["name"], j["d"], j["target"] / (CPR / 360.0 * j["gear"]))
                  for j in joints}, allow_untrusted=a.unhomed)
except safety.Unsafe as e:
    bus.shutdown()
    sys.exit(f"*** REFUSED by arm_safety: {e}")
trusted = not a.unhomed
if a.unhomed:
    print("*** --unhomed: NO limit, surface or self-collision checks on this move. Watch the arm.", flush=True)

f = open(a.csv, "w", newline="")
w = csv.writer(f)
w.writerow(["t"] + [f"{j['name']}_{k}" for j in joints for k in ("raw", "deg", "io")])
try:
    for j in joints:
        j["p0"] = query(j["id"], 0x31, 0.25)
        io = query(j["id"], 0x34, 0.25)
        if j["p0"] is None or io is None:
            sys.exit(f"{j['name']}: no reply")
        if (io & j["mask"]) != j["mask"]:
            sys.exit(f"{j['name']}: input already low (io=0x{io:02X}); refusing")
        print(f"{j['name'].upper()} 0x{j['id']:02X}: {j['deg']} deg {j['d']} = {j['pulses']} pulses, "
              f"start raw={j['p0']} io=0x{io:02X}", flush=True)
    for j in joints:
        send(j["id"], [0xF3, 0x01])
    time.sleep(0.3)
    for j in joints:
        s = a.speed
        send(j["id"], [0xFD, j["dirb"] | ((s >> 8) & 0x0F), s & 0xFF, a.accel,
                       (j["pulses"] >> 16) & 0xFF, (j["pulses"] >> 8) & 0xFF, j["pulses"] & 0xFF])
    t0 = time.time()
    exp_s = max(j["deg"] * j["gear"] / 360.0 / a.speed * 60.0 for j in joints)
    n = 0
    last_print = t0
    ios = {j["name"]: None for j in joints}
    while not stopped:
        now = time.time()
        row = [f"{now - t0:.4f}"]
        for j in joints:
            raw = query(j["id"], 0x31)
            if n % 8 == 0:
                io = query(j["id"], 0x34)
                if io is not None:
                    ios[j["name"]] = io
                    if (io & j["mask"]) != j["mask"]:
                        stop_all(f"{j['name']} endstop io=0x{io:02X}")
                        break
            if raw is None:
                row += ["", "", ios[j["name"]]]
                continue
            j["raw"] = raw
            j["hist"].append((now, raw))
            row += [raw, f"{(raw - j['p0']) * 360.0 / CPR / j['gear']:+.4f}", ios[j["name"]]]
            if abs(raw - j["p0"]) >= j["target"] - 30:
                j["done"] = True
            h = j["hist"]
            k = len(h) - 1
            while k > 0 and now - h[k][0] < 2.0:
                k -= 1
            if not j["done"] and now - t0 > 3.0 and now - h[k][0] >= 2.0 and abs(raw - h[k][1]) < 50:
                stop_all(f"{j['name']} HARD STALL at t={now - t0:.2f}s "
                         f"{(raw - j['p0']) * 360.0 / CPR / j['gear']:+.3f} deg")
                break
        if trusted and not stopped and all("raw" in j for j in joints):
            live = dict(raw_start)
            for j in joints:
                live[j["name"]] = j["raw"]
            why = safety.live_limit_problem(live, raw_start)
            if why:
                stop_all(f"SOFT LIMIT: {why}")
        # Lag abort: in a differential, one joint moving while the other is stuck
        # drives the wrist through a motion nobody commanded. Stop both as soon as
        # their progress (in joint degrees) differs by more than --max-lag.
        if not stopped and all("raw" in j for j in joints):
            prog = [abs(j["raw"] - j["p0"]) * 360.0 / CPR / j["gear"] for j in joints]
            if abs(prog[0] - prog[1]) > a.max_lag:
                stop_all(f"LAG {joints[0]['name']} {prog[0]:.2f} vs {joints[1]['name']} {prog[1]:.2f} deg "
                         f"at t={now - t0:.2f}s")
        w.writerow(row)
        n += 1
        if now - last_print > 1.0:
            print("  t=%5.1fs  " % (now - t0) + "  ".join(
                f"{j['name']} {(j.get('raw', j['p0']) - j['p0']) * 360.0 / CPR / j['gear']:+8.3f}" for j in joints), flush=True)
            last_print = now
        if all(j["done"] for j in joints):
            time.sleep(0.5)
            break
        if now - t0 > exp_s + 20:
            stop_all("timeout")
    for j in joints:
        fin = query(j["id"], 0x31, 0.25)
        if fin is not None:
            print(f"{j['name'].upper()}: {(fin - j['p0']) * 360.0 / CPR / j['gear']:+.3f} deg "
                  f"(commanded {j['deg']} {j['d']}) final raw={fin}", flush=True)
finally:
    for j in joints:
        send(j["id"], [0xF7])
    time.sleep(0.05)
    if a.leave_coils == "off" or stopped:
        for j in joints:
            send(j["id"], [0xF3, 0x00])
    f.close()
    if trusted:
        safety.after_move(bus, q3, f"joint_pair_move {a.j1} {a.d1} {a.deg1} {a.j2} {a.d2} {a.deg2}", True)
    bus.shutdown()
    print(f"coils {'off' if a.leave_coils == 'off' or stopped else 'LEFT ON'}. CSV: {a.csv}", flush=True)
