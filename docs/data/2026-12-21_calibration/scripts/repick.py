import sys, json, time
sys.argv = [sys.argv[0]]
exec(open("pick_zero_place.py").read().split("m = s.model()")[0])
g.SPEED.update({"x": 40, "y": 25, "z": 40, "a": 40, "tilt": 40})
m = s.model()
rec = json.load(open(LOG))
pick, lift = rec["pick_raw"], rec["lift_raw"]
print("gripper open ->", gripper([0x04], 1.5), flush=True)
t0 = time.time()
go_q(s.raw_to_q(lift), "over the spot", m)
t1 = time.time()
go_q(s.raw_to_q(pick), "down onto it", m)
t2 = time.time()
at = read()
print("grip pose vs last time (motor deg):",
      {k: round((at[k] - pick[k]) / s.cpd(k), 3) for k in pick}, flush=True)
print("close ->", gripper([0x01, 103], 1.0), flush=True)
time.sleep(0.4)
t3 = time.time()
go_q(s.raw_to_q(lift), "lift 2 in", m)
t4 = time.time()
print(f"TIMES: over {t1-t0:.1f}s, down {t2-t1:.1f}s, grip {t3-t2:.1f}s, lift {t4-t3:.1f}s, total {t4-t0:.1f}s", flush=True)
print("DONE")
