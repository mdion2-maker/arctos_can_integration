import sys, re
sys.argv = [sys.argv[0]]
src = open("pick_zero_place.py").read()
head = src.split("m = s.model()")[0]          # helpers only
exec(head)
g.SPEED.update({"x": 20, "y": 25, "z": 20, "a": 20, "tilt": 20})
m = s.model()
q = s.raw_to_q(read())
tip = g.Tip(m)
sol = g.solve(m, tip, tip(q) + [0, 0, 2 * 0.0254], q, down=True)
if sol is None:
    sys.exit("no safe lift pose")
go_q(sol[1], "lift clear 2 in", m)
go_q({k: 0.0 for k in ("x", "y", "z", "a", "tilt")}, "home", m)
print("final pose:", {k: round(v, 2) for k, v in s.raw_to_q(read()).items()})
print("DONE")
