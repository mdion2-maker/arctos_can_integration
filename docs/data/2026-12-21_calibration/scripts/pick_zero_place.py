#!/usr/bin/env python3
"""Holding an object: lift 2 in, go to the joint zeros, come back, put it down, open."""
import json, os, subprocess, sys, time
PKG = "/home/maggied/arctos_repo/ros2_package/arctos_can_control/arctos_can_control"
sys.path.insert(0, PKG)
import can
import arm_safety as s
import goto_xyz as g

LOG = "/tmp/claude-1000/s/949226423299/scratchpad/pick_zero_place.json"


def read():
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        return s.read_all(bus, g.query)
    finally:
        bus.shutdown()


def run_steps(steps, label):
    for k, dq, cmd in steps:
        print(f"== {label}: {k} {dq:+.1f} deg", flush=True)
        p = subprocess.run([sys.executable, os.path.join(PKG, cmd[0])] + cmd[1:], cwd=PKG,
                           capture_output=True, text=True)
        out = p.stdout + p.stderr
        for line in out.splitlines():
            if any(t in line for t in ("arrived", "final raw", "C:", "B:", "REFUSED", "***", "No reply")):
                print("   " + line.strip(), flush=True)
        if p.returncode != 0 or any(t in out for t in ("REFUSED", "***", "No reply")):
            sys.exit(f"STOPPED during '{label}' at the {k} move. Nothing after it was run.")


def go_q(qt, label, m):
    raw = read()
    q0 = s.raw_to_q(raw)
    qt = dict(qt)
    qt["roll"] = q0["roll"]
    steps, memo = g.plan(m, raw, qt)
    if steps is None:
        sys.exit(f"No safe move order for '{label}': " + "; ".join(sorted({v for v in memo.values() if v}))[:400])
    print(f"-- {label}: " + ", ".join(f"{k} {dq:+.1f}" for k, dq, _ in steps), flush=True)
    run_steps(steps, label)


def gripper(cmd, wait):
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        while bus.recv(0.0) is not None:
            pass
        bus.send(can.Message(arbitration_id=0x07, data=cmd, is_extended_id=False))
        t = time.time()
        while time.time() - t < wait:
            r = bus.recv(0.05)
            if r is not None and r.arbitration_id == 0x17 and len(r.data) >= 3 and r.data[2] == 0xA5:
                return r.data[1]
    finally:
        bus.shutdown()


m = s.model()
pick = read()
q_pick = s.raw_to_q(pick)
print("pick pose:", {k: round(v, 2) for k, v in q_pick.items()}, flush=True)
json.dump({"pick_raw": pick}, open(LOG, "w"))

# 1. lift straight up 2 in, gripper still pointing down
tip = g.Tip(m)
t0 = tip(q_pick)
sol = g.solve(m, tip, t0 + [0, 0, 2 * 0.0254], q_pick, down=True)
if sol is None:
    sys.exit("no safe lift pose")
q_lift = sol[1]
go_q(q_lift, "lift 2 in", m)
lift = read()
json.dump({"pick_raw": pick, "lift_raw": lift}, open(LOG, "w"))

# 2. all joints to zero (roll stays parked)
go_q({k: 0.0 for k in ("x", "y", "z", "a", "tilt")}, "to zero", m)
print("at zero; holding 3 s", flush=True)
time.sleep(3)

# 3. back to the lift pose, then down to the exact pick pose
go_q(s.raw_to_q(lift), "back above the spot", m)
go_q(q_pick, "lower onto the spot", m)
fin = read()
err = {k: round((fin[k] - pick[k]) / s.cpd(k), 3) for k in pick}
print("back at pick pose; per-motor difference (deg):", err, flush=True)

# 4. release
print("open ->", gripper([0x04], 2.0), flush=True)
print("DONE", flush=True)
