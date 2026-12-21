#!/usr/bin/env python3
"""Move Joint A (0x04) clockwise while polling B (0x05) and C (0x06).
Stops A with 0xF7 if B or C misses 3 polls or jumps more than 2000 counts (a reset
or dragged joint), on an A endstop, a 2 s stall or a timeout. Coils off on exit.

    python3 joint_move_watch.py 60 20 out.csv   # degrees, speed, csv

Written 2026-12-04 after the wrist drivers lost power during an A move.
"""
import can, csv, sys, time
DEG, SPEED = float(sys.argv[1]), int(sys.argv[2]); CSV = sys.argv[3]
A, GEAR, CWB = 0x04, 48.0, 0x80   # cw seen from A's motor toward the end effector (flipped 2026-12-21)
bus = can.interface.Bus(channel="can0", interface="socketcan")
def send(i, d): bus.send(can.Message(arbitration_id=i, data=d+[(i+sum(d))&0xFF], is_extended_id=False))
def q(i, op, t=0.05):
    while bus.recv(0) is not None: pass
    send(i, [op]); end = time.time()+t
    while time.time() < end:
        r = bus.recv(max(0, end-time.time()))
        if r is not None and r.arbitration_id == i and r.data[0] == op:
            return int.from_bytes(r.data[1:7], "big", signed=True) if len(r.data) == 8 else r.data[1]
    return None
def stopA(why):
    send(A, [0xF7]); time.sleep(0.05); send(A, [0xF7]); print("*** STOP:", why, flush=True)
pulses = round(DEG*GEAR/360*3200); tgt = pulses*16384/3200; cpd = GEAR*16384/360
f = open(CSV, "w", newline=""); w = csv.writer(f); w.writerow(["t","a_raw","b_raw","c_raw","a_io"])
miss = {5: 0, 6: 0}; t0 = time.time()
try:
    p0 = q(A, 0x31, 0.25); b0 = q(5, 0x31, 0.25); c0 = q(6, 0x31, 0.25)
    print(f"start A={p0} B={b0} C={c0}", flush=True)
    send(A, [0xF3, 1]); time.sleep(0.3)
    send(A, [0xFD, CWB | ((SPEED >> 8) & 0x0F), SPEED & 0xFF, 2, (pulses>>16)&255, (pulses>>8)&255, pulses&255])
    hist = []; last = 0; n = 0; reason = None
    while True:
        now = time.time(); a = q(A, 0x31); b = q(5, 0x31); c = q(6, 0x31)
        io = q(A, 0x34) if n % 5 == 0 else None; n += 1
        w.writerow([f"{now-t0:.3f}", a, b, c, io])
        for i, v in ((5, b), (6, c)):
            miss[i] = miss[i]+1 if v is None else 0
            if miss[i] >= 3: reason = f"joint 0x0{i} stopped answering"
        if b is not None and b0 is not None and abs(b - b0) > 2000: reason = f"B jumped {b0} -> {b} (reset or dragged)"
        if c is not None and c0 is not None and abs(c - c0) > 2000: reason = f"C jumped {c0} -> {c} (reset or dragged)"
        if io is not None and (io & 0b11) != 0b11: reason = f"A endstop io=0x{io:02X}"
        if a is None: continue
        hist.append((now, a))
        if abs(a-p0) >= tgt-30: print(f"done: A {(a-p0)/cpd:+.3f} deg in {now-t0:.1f}s", flush=True); break
        k = len(hist)-1
        while k > 0 and now-hist[k][0] < 2.0: k -= 1
        if now-t0 > 3 and now-hist[k][0] >= 2.0 and abs(a-hist[k][1]) < 50: reason = "A stall"
        if now-t0 > DEG*GEAR/360/SPEED*60 + 15: reason = "timeout"
        if reason: stopA(reason); break
        if now-last > 3: print(f"  A {(a-p0)/cpd:+7.2f} deg   B={b} C={c}", flush=True); last = now
finally:
    send(A, [0xF7]); time.sleep(0.05); send(A, [0xF3, 0]); f.close()
    time.sleep(0.2); print(f"end A={q(A,0x31,0.25)} B={q(5,0x31,0.25)} C={q(6,0x31,0.25)}; A coils off", flush=True); bus.shutdown()
