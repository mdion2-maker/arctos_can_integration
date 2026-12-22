#!/usr/bin/env python3
"""Pick an object from above: open, come down over it, grip, lift straight up.

    python3 pick.py X Y Z                 # grasp height Z (inches, base frame)
    python3 pick.py X Y Z --stop-above    # only open and go to the point above it
    python3 pick.py X Y Z --from-above    # already above it: lower, grip, lift
    python3 pick.py X Y Z --place         # holding it: down to Z, open, lift

Every move is goto_xyz.py --down, so all joints move together and the tip goes
(nearly) straight down and up. On 2026-12-21 the lift ran one joint at a time and
dragged the object 1.27 in sideways before it rose (owner's video).
"""
import argparse
import os
import subprocess
import sys
import time

import can

HERE = os.path.dirname(os.path.abspath(__file__))
OPEN = [0x04]
CLOSE = [0x01, 103]       # 100 closes onto the stop; 103 rests (firmware/arctos_gripper/README.md)


def gripper(cmd, wait=1.5):
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        while bus.recv(0.0) is not None:
            pass
        bus.send(can.Message(arbitration_id=0x07, data=cmd, is_extended_id=False))
        end = time.time() + wait
        while time.time() < end:
            r = bus.recv(0.05)
            if r is not None and r.arbitration_id == 0x17 and len(r.data) >= 3 and r.data[2] == 0xA5:
                return r.data[1]
    finally:
        bus.shutdown()
    return None


def goto(x, y, z, label):
    print(f"== {label}: ({x:.2f}, {y:.2f}, {z:.2f}) in", flush=True)
    t = time.time()
    p = subprocess.run([sys.executable, os.path.join(HERE, "goto_xyz.py"), str(x), str(y), str(z),
                        "--down", "--yes"], cwd=HERE, capture_output=True, text=True)
    out = p.stdout + p.stderr
    for line in out.splitlines():
        if any(k in line for k in ("moving together", "arrived", "STOPPED", "caught", "REFUSED",
                                   "done.", "***", "not safe", "No ")):
            print("   " + line.strip(), flush=True)
    if p.returncode != 0:      # a C catch prints STOPPED, then recovers: go by the exit code
        sys.exit(f"STOPPED at '{label}'. Nothing after it was run.")
    return time.time() - t


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("x", type=float)
    ap.add_argument("y", type=float)
    ap.add_argument("z", type=float, help="grasp height of the tip")
    ap.add_argument("--above", type=float, default=2.0, help="approach height over the grasp (in)")
    ap.add_argument("--lift", type=float, default=2.0, help="lift after gripping (in)")
    ap.add_argument("--stop-above", action="store_true")
    ap.add_argument("--from-above", action="store_true")
    ap.add_argument("--place", action="store_true", help="put down at Z, open, lift")
    a = ap.parse_args()
    t0 = time.time()
    if a.place:
        goto(a.x, a.y, a.z + a.above, "above the spot")
        goto(a.x, a.y, a.z, "down to the spot")
        print("gripper open ->", gripper(OPEN), flush=True)
        time.sleep(0.4)
        goto(a.x, a.y, a.z + a.lift, f"lift {a.lift:.1f} in")
        print(f"DONE in {time.time() - t0:.1f}s", flush=True)
        return
    if not a.from_above:
        print("gripper open ->", gripper(OPEN), flush=True)
        goto(a.x, a.y, a.z + a.above, "above the object")
        if a.stop_above:
            print("stopped above, as asked")
            return
    goto(a.x, a.y, a.z, "down onto it")
    print("gripper close ->", gripper(CLOSE), flush=True)
    time.sleep(0.4)
    goto(a.x, a.y, a.z + a.lift, f"lift {a.lift:.1f} in")
    print(f"DONE in {time.time() - t0:.1f}s", flush=True)


if __name__ == "__main__":
    main()
