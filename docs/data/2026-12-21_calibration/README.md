# 2026-12-21 calibration data

CSV traces (gzipped) from the late-evening calibration. See the Engineering Log sections
"2026-12-21 (late)" and "2026-12-21 (night)".

- `cal_x_*`, `x_cw*`: X homed on IN_2 (CCW approach), zero 17,236 counts CW of the trip.
- `cal_y_*`: Y homed on IN_1 (CW approach), zero 304,250 counts CCW of the trip.
- `cal_z_*`: Z homed on IN_1 (CW approach), zero 582,571 counts CCW of the trip.
- `cal_a_*`: A trip, then 92.0 deg through it to the zero. A's "ccw" in these files is today's "cw"
  (the label was flipped partway through).
- `cal_w_*`: wrist tilt to B's Dir sensor (the top, with A at zero), including the C CW catch stops
  (`cal_w_top2`..`top4`), then 45.8 deg back to the tilt zero.
- `cal_r_*`: roll onto C's roll sensor; the trip is the roll zero; park 5 deg off.
- `mirror_w.csv`: the last wrist move from the RViz direction check.

`scripts/`: `gripper_test.py` (gripper query/open/close/set), and `zero_joint_states.py` +
`view_zero.sh`, used to show the URDF's zero pose in RViz before the mirror existed.

## Pick and place (after power-up)

- `pick_pose.json`: motor counts of the grip pose and the pose 2 in above it.
- `scripts/pick_zero_place.py`: lift, go to the joint zeros, return, set down, open.
- `scripts/go_home.py`, `scripts/repick.py`, `scripts/drop_home.py`: the later runs. They import the
  helpers from `pick_zero_place.py` and use scratchpad paths, so they are a record, not tools.
