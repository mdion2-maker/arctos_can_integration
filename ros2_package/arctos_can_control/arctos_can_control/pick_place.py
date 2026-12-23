#!/usr/bin/env python3
"""Pick a piece up and/or set it down, then go home.

    python3 pick_place.py --pick X Y Z x                     # open, pick, bring it home
    python3 pick_place.py --place X Y Z y                    # set down what it holds, go home
    python3 pick_place.py --pick X Y Z x --place X Y Z y     # pick here, set down there, home
    ... --dry-run                                            # check the spots, move nothing

Inches, base frame (z too); the last letter is the axis the fingers line up along.
goto_xyz.py does every move with its checks: low spots are reached from 5 in straight
above and left straight up. Anything that fails ends the run there, so the arm never
leaves a spot without the gripper answering. The gripper cannot feel whether it holds
the piece. Set down at the height it was picked at if both surfaces are level.
"""
import argparse
import os
import subprocess
import sys
import time

import pick

HERE = os.path.dirname(os.path.abspath(__file__))


def goto(*args):
    rc = subprocess.run([sys.executable, "-u", os.path.join(HERE, "goto_xyz.py"), *args], cwd=HERE).returncode
    if rc:
        sys.exit(f"STOPPED: that move did not finish (exit {rc}); nothing after it was run.")


def grip(cmd, name):
    print(f"== gripper: {name}", flush=True)
    a = pick.gripper(cmd)
    if a is None:
        sys.exit(f"STOPPED: the gripper did not answer '{name}'.")
    print(f"gripper {name}: {a} deg", flush=True)
    time.sleep(1.0)          # let the servo get there


def spot(v, ap):
    try:
        [float(u) for u in v[:3]]
        assert v[3] in ("x", "y")
    except (ValueError, AssertionError):
        ap.error("a spot is X Y Z and then x or y")
    return [*v[:3], "--align", v[3]]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--pick", nargs=4, metavar=("X", "Y", "Z", "AXIS"))
    ap.add_argument("--place", nargs=4, metavar=("X", "Y", "Z", "AXIS"))
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    if not (a.pick or a.place):
        ap.error("give --pick, --place or both")
    src = spot(a.pick, ap) if a.pick else None
    dst = spot(a.place, ap) if a.place else None
    for name, where in (("pick", src), ("place", dst)):      # refuse before touching anything
        if where:
            print(f"== check the {name} spot", flush=True)
            goto(*where, "--dry-run")
    if a.dry_run:
        return
    if src:
        grip(pick.OPEN, "open")
        print("== go to the piece", flush=True)
        goto(*src, "--yes")
        grip(pick.CLOSE, "closed")
    if dst:
        print("== carry it to the place spot", flush=True)
        goto(*dst, "--yes")
        grip(pick.OPEN, "open")
    print("== go home", flush=True)
    goto("--home", "--yes")
    print("Home. " + ("Check that the piece is where it should be." if dst
                      else "Check that the piece is in the gripper."), flush=True)


if __name__ == "__main__":
    main()
