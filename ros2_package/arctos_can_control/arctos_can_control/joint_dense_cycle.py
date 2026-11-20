#!/usr/bin/env python3
"""Dense-logged CW/CCW cycle on one joint, single process, coils on throughout.

    python3 joint_dense_cycle.py --csv run.csv                       # Joint C, 20 deg cw,ccw, speed 10
    python3 joint_dense_cycle.py --speed 25 --deg 360 --csv run.csv
    python3 joint_dense_cycle.py --legs cw,ccw,cw,ccw --csv run.csv  # repeat cycles
    python3 joint_dense_cycle.py --id 0x05 --cw-byte 0x00 --csv b.csv  # Joint B

Defaults are Joint C (0x06, 67.82:1, clockwise byte 0x80). Each leg is a bounded
0xFD move; the next leg starts 0.5 s after arrival with the coils left on.

Polls 0x31 (encoder) and 0x39 (shaft angle error) as fast as the bus allows,
about 150-180 Hz on slcan, writes every sample to CSV, and flags intervals where
motion slows below 30% of cruise. That live flag averages over 150 ms, so it
UNDERSTATES short stops: on 2026-11-20 it reported Joint C "slowing to 15-29%"
where the raw samples showed ~100 ms dead stops. Run joint_hitch_period.py on
the CSV for the real picture.

Aborts (0xF7, coils off) on: an endstop going low, no motion for 2 s, timeout,
Ctrl-C or SIGTERM. 0xF7 is also sent on every normal exit.

Encoder is motor-side: this logs the motor, not the joint output.
"""
import argparse, csv, signal, sys, time
import can

CPR = 16384
USTEP_REV = 3200.0

ap = argparse.ArgumentParser()
ap.add_argument("--id", type=lambda x: int(x, 0), default=0x06)
ap.add_argument("--gear", type=float, default=67.82)
ap.add_argument("--cw-byte", type=lambda x: int(x, 0), default=0x80)
ap.add_argument("--deg", type=float, default=20.0)
ap.add_argument("--speed", type=int, default=10)
ap.add_argument("--accel", type=int, default=2)
ap.add_argument("--legs", default="cw,ccw")
ap.add_argument("--csv", required=True)
a = ap.parse_args()

bus = can.interface.Bus(channel="can0", interface="socketcan")
ID = a.id


def send(d):
    bus.send(can.Message(arbitration_id=ID, data=d + [(ID + sum(d)) & 0xFF], is_extended_id=False))


def query(op, timeout=0.05):
    while bus.recv(0.0) is not None:
        pass
    send([op])
    end = time.time() + timeout
    while time.time() < end:
        r = bus.recv(max(0.0, end - time.time()))
        if r is not None and r.arbitration_id == ID and r.data[0] == op:
            if len(r.data) == 3:
                return r.data[1]
            if len(r.data) == 8:
                return int.from_bytes(r.data[1:7], "big", signed=True)
            if len(r.data) == 6:  # 0x39: int32
                return int.from_bytes(r.data[1:5], "big", signed=True)
    return None


def stop(*_):
    send([0xF7])
    time.sleep(0.05)
    send([0xF7])
    print("*** 0xF7 sent", flush=True)
    sys.exit(1)


signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)

cpd = a.gear * CPR / 360.0
pulses = round(a.deg * a.gear / 360.0 * USTEP_REV)
target_counts = pulses * CPR / USTEP_REV
exp_rate = a.speed / 60.0 * CPR  # counts/s at cruise
f = open(a.csv, "w", newline="")
w = csv.writer(f)
w.writerow(["t", "leg", "raw", "deg", "shaft_err", "io"])
t0 = time.time()
ok = True

try:
    io = query(0x34, 0.25)
    p = query(0x31, 0.25)
    if p is None or io is None:
        sys.exit("no reply")
    print(f"start raw={p} io=0x{io:02X}  expect {exp_rate:.0f} counts/s cruise, "
          f"{target_counts:.0f} counts per leg", flush=True)
    send([0xF3, 0x01])
    time.sleep(0.3)
    for leg in a.legs.split(","):
        d = a.cw_byte if leg == "cw" else (a.cw_byte ^ 0x80)
        p0 = query(0x31, 0.25)
        send([0xFD, d | ((a.speed >> 8) & 0x0F), a.speed & 0xFF, a.accel,
              (pulses >> 16) & 0xFF, (pulses >> 8) & 0xFF, pulses & 0xFF])
        ts = time.time()
        samples = []          # (t, raw)
        pauses = []
        in_pause = None
        last_print = ts
        exp_s = a.deg * a.gear / 360.0 / a.speed * 60.0
        n = 0
        while True:
            now = time.time()
            raw = query(0x31)
            err = query(0x39)
            if n % 10 == 0:
                io = query(0x34)
                if io is not None and (io & 0b11) != 0b11:
                    print(f"*** endstop io=0x{io:02X}", flush=True)
                    stop()
            n += 1
            if raw is None:
                continue
            tl = now - ts
            w.writerow([f"{now - t0:.4f}", leg, raw, f"{(raw - p0) / cpd:+.4f}", err, io])
            samples.append((now, raw))
            done = abs(raw - p0)
            # pause detection over a 150 ms window, past 1.0 s accel ramp,
            # and not inside the final 3% (decel ramp)
            j = len(samples) - 1
            while j > 0 and now - samples[j][0] < 0.15:
                j -= 1
            if tl > 1.0 and done < 0.97 * target_counts and now - samples[j][0] >= 0.15:
                rate = abs(raw - samples[j][1]) / (now - samples[j][0])
                if rate < 0.3 * exp_rate:
                    if in_pause is None:
                        in_pause = [tl, (raw - p0) / cpd, rate]
                    in_pause[2] = min(in_pause[2], rate)
                elif in_pause is not None:
                    pauses.append((in_pause[0], tl, in_pause[1], in_pause[2]))
                    in_pause = None
            if now - last_print > 1.0:
                print(f"  {leg} t={tl:5.1f}s {(raw - p0) / cpd:+8.3f} deg  shaft_err={err}", flush=True)
                last_print = now
            if done >= target_counts - 30:
                break
            # hard stall: no motion for 2 s
            k = len(samples) - 1
            while k > 0 and now - samples[k][0] < 2.0:
                k -= 1
            if tl > 3.0 and now - samples[k][0] >= 2.0 and abs(raw - samples[k][1]) < 50:
                print(f"*** HARD STALL {leg} at t={tl:.2f}s {(raw - p0) / cpd:+.3f} deg", flush=True)
                ok = False
                stop()
            if tl > exp_s + 20:
                print("*** timeout", flush=True)
                ok = False
                stop()
        if in_pause is not None:
            pauses.append((in_pause[0], tl, in_pause[1], in_pause[2]))
        time.sleep(0.5)
        fin = query(0x31, 0.25)
        dur = samples[-1][0] - ts
        print(f"  {leg} done: {(fin - p0) / cpd:+.3f} deg in {dur:.1f}s, {len(samples)} samples "
              f"({len(samples) / dur:.0f} Hz)", flush=True)
        if pauses:
            for (a0, a1, dg, mr) in pauses:
                print(f"  !! {leg} slowdown t={a0:.2f}-{a1:.2f}s ({(a1 - a0) * 1000:.0f} ms) at {dg:+.3f} deg, "
                      f"min rate {mr:.0f} c/s ({100 * mr / exp_rate:.0f}% of cruise)", flush=True)
        else:
            print(f"  {leg}: no pauses or slowdowns below 30% of cruise", flush=True)
finally:
    send([0xF7])
    time.sleep(0.05)
    send([0xF3, 0x00])
    f.close()
    bus.shutdown()
    print(f"coils off. CSV: {a.csv}", flush=True)
