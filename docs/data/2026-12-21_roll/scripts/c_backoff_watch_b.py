"""C alone, ccw, up to MAXDEG; stop 1 deg after B's IO clears. Stall/timeout aborts. Coils off on exit."""
import can, csv, sys, time
MAXDEG, SPEED, CSV = float(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
C, B, GEAR, DIRB = 0x06, 0x05, 67.82, 0x80 ^ 0x80   # C cw byte is 0x80, so ccw = 0x00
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
def stop(why):
    send(C, [0xF7]); time.sleep(0.03); send(C, [0xF7]); print("*** STOP:", why, flush=True)
cpd = GEAR*16384/360; pulses = round(MAXDEG*GEAR/360*3200)
f = open(CSV, "w", newline=""); w = csv.writer(f); w.writerow(["t","c_raw","c_deg","b_raw","b_io"])
try:
    c0 = q(C, 0x31, .25); b0 = q(B, 0x31, .25); bio = q(B, 0x34, .25)
    print(f"start C={c0} B={b0} B_io=0x{bio:02X}", flush=True)
    send(C, [0xF3, 1]); time.sleep(0.3)
    send(C, [0xFD, DIRB, SPEED, 2, (pulses>>16)&255, (pulses>>8)&255, pulses&255])
    t0 = time.time(); clear_at = None; hist = []
    exp = MAXDEG*GEAR/360/SPEED*60
    while True:
        now = time.time(); c = q(C, 0x31); bio = q(B, 0x34); b = q(B, 0x31)
        if c is None: continue
        deg = (c-c0)/cpd; w.writerow([f"{now-t0:.3f}", c, f"{deg:+.4f}", b, bio]); hist.append((now, c))
        if b is not None and abs(b-b0) > 2000: stop(f"B dragged {b-b0} counts"); break
        if clear_at is None and bio is not None and (bio & 3) == 3:
            clear_at = deg; print(f"B CLEARED at C {deg:+.3f} deg raw={c}", flush=True)
        if clear_at is not None and abs(deg-clear_at) >= 1.0: stop("1 deg past clear"); break
        old = [h for h in hist if now-h[0] >= 2.0]
        if now-t0 > 3 and old and abs(c-old[-1][1]) < 50: stop(f"stall at {deg:+.3f}"); break
        if abs(c-c0) >= pulses*16384/3200 - 30: print("reached max without clearing", flush=True); break
        if now-t0 > exp+20: stop("timeout"); break
    time.sleep(0.3); fin = q(C, 0x31, .25)
    print(f"C moved {(fin-c0)/cpd:+.3f} deg, final raw={fin}; B io now 0x{q(B,0x34,.25):02X}", flush=True)
finally:
    send(C, [0xF7]); time.sleep(0.05); send(C, [0xF3, 0]); f.close(); bus.shutdown(); print("C coils off")
