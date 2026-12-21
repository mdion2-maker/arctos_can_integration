import sys, json, time
sys.argv = [sys.argv[0]]
exec(open("pick_zero_place.py").read().split("m = s.model()")[0])
g.SPEED.update({"x": 40, "y": 25, "z": 40, "a": 40, "tilt": 40})
m = s.model()
rec = json.load(open(LOG))
pick, lift = rec["pick_raw"], rec["lift_raw"]
go_q(s.raw_to_q(pick), "down onto the spot", m)
print("open ->", gripper([0x04], 1.5), flush=True)
time.sleep(0.5)
go_q(s.raw_to_q(lift), "lift clear 2 in", m)
go_q({k: 0.0 for k in ("x", "y", "z", "a", "tilt")}, "home", m)
print("final pose:", {k: round(v, 2) for k, v in s.raw_to_q(read()).items()})
print("DONE")
