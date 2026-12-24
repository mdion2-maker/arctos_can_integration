#!/usr/bin/env python3
"""Home every joint at once: X, Y, Z, A and the wrist each run home_all.py --near
as their own process, side by side.

    python3 home_fast.py            # asks first
    python3 home_fast.py --yes
    python3 home_fast.py --force    # positions not trusted, but the arm has not been
                                    # moved by hand since the last homing

Only for an arm still near the zeros of its last homing (positions trusted, or
--force): each joint goes fast to just short of where its sensor was, then creeps
in as usual. If any joint fails, all are stopped. Positions are recorded as trusted
only when every joint asked for finishes.

Safety: checked 2026-12-22 with the pen on. Every combination of X, Y, Z, A between
zero and their sensors, with any wrist tilt from -130 to +30 deg and any roll, is
clear of the table and of the arm itself in arm_safety's model.
"""
import argparse
import os
import queue
import subprocess
import sys
import threading
import time

import can

import arm_safety as s
import motion

HERE = os.path.dirname(os.path.abspath(__file__))
JOBS = ["x", "y", "z", "a", "wrist"]


def stop_everything():
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        for _ in range(2):
            for i in range(1, 7):
                motion._send(bus, i, [0xF7])
            time.sleep(0.02)
        for i in range(1, 7):
            motion._send(bus, i, [0xF3, 0])
    finally:
        bus.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--yes", action="store_true")
    ap.add_argument("--force", action="store_true",
                    help="positions not trusted, but the arm is still near its last zeros")
    ap.add_argument("--only", nargs="+", choices=JOBS, default=JOBS,
                    help="home only these; the others must already be trusted")
    a = ap.parse_args()
    if a.force and set(a.only) != set(JOBS):
        ap.error("--force needs every joint homed: the ones left out would be recorded as trusted")

    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        raw = s.read_all(bus, motion.query)
    finally:
        bus.shutdown()
    why = s.trust_problem(raw)
    if why and not a.force:
        sys.exit(f"positions not trusted ({why}).\n    home_fast needs the arm near its last zeros; "
                 f"if nobody moved it by hand, rerun with --force. Otherwise use home_all.py.")
    if not a.yes and input("Home all joints at once? [y/N] ").strip().lower() != "y":
        sys.exit("nothing moved.")

    t0 = time.time()
    out = queue.Queue()
    procs = {}
    for j in a.only:
        p = subprocess.Popen([sys.executable, "-u", os.path.join(HERE, "home_all.py"), "--near", "--yes",
                              "--no-record", "--only", j], cwd=HERE, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True, bufsize=1)
        procs[j] = p

        def reader(name, proc):
            for line in proc.stdout:
                out.put((name, line.rstrip()))
            proc.wait()
            out.put((name, None))

        threading.Thread(target=reader, args=(j, p), daemon=True).start()

    running, failed = set(a.only), []
    try:
        while running:
            name, line = out.get()
            if line is None:
                running.discard(name)
                rc = procs[name].returncode
                print(f"[{time.time() - t0:5.1f}s] {name.upper()}: " + ("homed" if rc == 0 else f"FAILED (exit {rc})"),
                      flush=True)
                if rc != 0 and not failed:
                    failed.append(name)
                    stop_everything()
                    for p in procs.values():
                        if p.poll() is None:
                            p.terminate()
                continue
            if line.startswith(("NOTE", "      Before", "== ", "Done")):
                continue
            print(f"[{time.time() - t0:5.1f}s] {name.upper():5s} {line.strip()}", flush=True)
    except KeyboardInterrupt:
        stop_everything()
        for p in procs.values():
            if p.poll() is None:
                p.terminate()
        sys.exit("*** stopped (Ctrl-C): 0xF7 and coils off sent to all joints")

    if failed:
        sys.exit(f"*** {failed[0].upper()} failed: everything stopped. Positions NOT recorded.")
    bus = can.interface.Bus(channel="can0", interface="socketcan")
    try:
        s.record(s.read_all(bus, motion.query), "home_fast")
    finally:
        bus.shutdown()
    print(f"{', '.join(j.upper() for j in a.only)} homed in {time.time() - t0:.0f}s. Positions recorded as trusted.")


if __name__ == "__main__":
    main()
