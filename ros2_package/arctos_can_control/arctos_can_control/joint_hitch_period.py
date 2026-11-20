#!/usr/bin/env python3
"""Find speed dips in a joint_dense_cycle.py CSV and test which rotation period they follow.

    python3 joint_hitch_period.py run.csv 6827      # expected cruise counts/s = speed/60*16384
    python3 joint_hitch_period.py run.csv.gz 2731

Dips are local minima of the 100 ms average rate below 60% of cruise, outside the
first second and the last 0.6 deg. For each leg direction it prints the spacing
between dips in motor revolutions, and the candidate periods (0.2-3 motor rev)
whose phase the dips lock to best (vector strength, 1.0 = perfectly periodic).
A period of exactly 1 motor rev (or 1/50) suggests encoder calibration or the
motor itself; any other fixed period means a part turning at a different rate,
i.e. something in the gear train. Legs with the same direction are pooled.
"""
import csv, gzip, math, sys

path, exp = sys.argv[1], float(sys.argv[2])   # csv, expected cruise counts/s
CPR = 16384
rows = list(csv.DictReader(gzip.open(path, 'rt') if path.endswith('.gz') else open(path)))
legs = {}
for r in rows:
    legs.setdefault(r["leg"], []).append((float(r["t"]), int(r["raw"]), float(r["deg"])))

for leg, s in legs.items():
    t0 = s[0][0]
    # rate over 100 ms windows
    rates = []
    k = 0
    for j in range(len(s)):
        while s[j][0] - s[k][0] > 0.1:
            k += 1
        if k > 0 and s[j][0] - s[k - 1][0] >= 0.1:
            r = abs(s[j][1] - s[k - 1][1]) / (s[j][0] - s[k - 1][0]) / exp
            rates.append((s[j][0] - t0, s[j][1], s[j][2], r))
    tot = abs(s[-1][2] - s[0][2])
    cruise = [x for x in rates if x[0] > 1.0 and abs(x[2]) < tot - 0.6]
    # local minima below 60%
    dips = []
    for i in range(1, len(cruise) - 1):
        if cruise[i][3] < 0.6 and cruise[i][3] <= cruise[i - 1][3] and cruise[i][3] <= cruise[i + 1][3]:
            if dips and cruise[i][0] - dips[-1][0] < 0.25:
                if cruise[i][3] < dips[-1][3]:
                    dips[-1] = cruise[i]
                continue
            dips.append(cruise[i])
    print(f"\n== {leg}: {tot:.2f} deg, {len(s)} samples, {len(dips)} dips <60%")
    if len(dips) < 3:
        for d in dips:
            print(f"   t={d[0]:.2f}s {d[2]:+.3f} deg rate {d[3]*100:.0f}%")
        continue
    raws = [d[1] for d in dips]
    gaps = [abs(b - a) / CPR for a, b in zip(raws, raws[1:])]
    gaps_s = sorted(gaps)
    print(f"   gap between dips, motor rev: median {gaps_s[len(gaps)//2]:.3f}  "
          f"min {gaps_s[0]:.3f}  max {gaps_s[-1]:.3f}")
    print(f"   min rate {min(d[3] for d in dips)*100:.0f}%  median "
          f"{sorted(d[3] for d in dips)[len(dips)//2]*100:.0f}%")
    # phase-lock test over candidate periods (in motor rev): vector strength
    best = []
    p = 0.2
    while p <= 3.0:
        cx = sum(math.cos(2 * math.pi * (r / CPR) / p) for r in raws)
        sy = sum(math.sin(2 * math.pi * (r / CPR) / p) for r in raws)
        best.append((math.hypot(cx, sy) / len(raws), p))
        p += 0.0005
    best.sort(reverse=True)
    shown = []
    for vs, p in best:
        if all(abs(p - q) > 0.02 for q in shown):
            shown.append(p)
            print(f"   period {p:.4f} motor rev ({p * 360:.1f} motor deg): phase lock {vs:.2f}")
        if len(shown) == 4:
            break
    # worst 5
    for d in sorted(dips, key=lambda x: x[3])[:5]:
        print(f"   worst: t={d[0]:6.2f}s {d[2]:+8.3f} deg  motor angle {(d[1] % CPR) * 360 / CPR:6.1f}  rate {d[3]*100:.0f}%")
