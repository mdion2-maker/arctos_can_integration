#!/usr/bin/env python3
"""Report dips below 5% of cruise in a joint_dense_cycle.py CSV, skipping the
first and last second of each leg (ramps). The owner's reporting threshold.

    python3 joint_dips.py run.csv 4096   # csv (.gz ok), cruise counts/s = speed*16384/60
"""
import csv, gzip, sys
path, exp = sys.argv[1], float(sys.argv[2])
op = gzip.open if path.endswith(".gz") else open
rows = list(csv.DictReader(op(path, "rt")))
legs = []
for r in rows:
    if not legs or legs[-1][0] != r["leg"] or (len(legs[-1][1]) and float(r["t"]) - legs[-1][1][-1][0] > 0.4):
        legs.append((r["leg"], []))
    legs[-1][1].append((float(r["t"]), int(r["raw"]), float(r["deg"])))
for i, (name, s) in enumerate(legs):
    t0, t1 = s[0][0] + 1.0, s[-1][0] - 1.0   # skip accel/decel ramps
    dips, cur, j = [], None, 0
    for k in range(len(s)):
        t = s[k][0]
        while s[j][0] < t - 0.05: j += 1
        if t < t0 or t > t1 or t - s[j][0] < 0.04: continue
        rate = abs(s[k][1] - s[j][1]) / (t - s[j][0]) / exp
        if rate < 0.05:
            if cur is None: cur = [t, t, s[k][2]]
            cur[1] = t
        elif cur: dips.append(cur); cur = None
    if cur: dips.append(cur)
    tot = abs(s[-1][2] - s[0][2])
    print(f"  leg {i+1} {name:3s} {tot:6.2f} deg  dips<5%: {len(dips)}" + "".join(f"\n     at {d[2]:+.2f} deg, {1000*(d[1]-d[0]+0.05):.0f} ms" for d in dips))
