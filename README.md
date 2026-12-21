# Arctos Arm — CAN Control, Calibration and Safety

Tools, firmware and a full engineering record for running an
[Arctos](https://github.com/Arctos-Robotics/ros2_arctos) 6-axis robot arm over CAN, from
first bring-up to moving the gripper to a point in space.

The arm uses six MKS SERVO42D/57D closed-loop stepper drivers and an Arduino-based gripper,
all on one CAN bus driven from Linux through a CANable adapter.

**What works today**

- All six joints and the gripper verified on the bus, with confirmed directions.
- Every joint calibrated to the URDF's zero pose from its endstops; `home_all.py` repeats it after a power-up.
- RViz mirror of the real arm (`joint_state_mirror.py`).
- A safety layer on every guarded move: trusted positions, soft limits, the table surface and self-collision, checked against the URDF meshes.
- Moving the gripper tip to an x, y, z point, optionally pointing straight down: `goto_xyz.py`.
- Pick-and-place repeatability: every motor back within 0.003° of the recorded counts (X 0.05°).

> **Active development.** The engineering log records every session, including findings
> that turned out wrong, with corrections attached.

---

## Quick start

From `ros2_package/arctos_can_control/arctos_can_control/`, after powering on:

```bash
# 1. CAN up (see docs/BASIC_CAN_COMMANDS.pdf); then check every joint answers
python3 can_id_scan.py

# 2. Home: zeros are lost at every power-off
python3 home_all.py --dry-run        # show the plan
python3 home_all.py                  # asks before each joint

# 3. Move the gripper tip (inches, base frame)
python3 goto_xyz.py 0 15 4 --down    # gripper pointing straight down
python3 goto_xyz.py 0 15 4 --dry-run # plan and check only

# Optional: watch the real arm in RViz
python3 joint_state_mirror.py
```

**Base frame:** origin on the table under the base, **+x toward X's motor** (the front),
+z up. At the zero pose the arm lies along +x.

`python3 arm_safety.py status` shows the pose, the clearances and whether the positions are
trusted. If the arm hasn't moved since a guarded move but the record is lost, compare it with
RViz and run `python3 arm_safety.py accept`.

---

## Status

| Joint | Driver | Gear | Endstops | Notes |
|---|---|---|---|---|
| **X** | 57D | 13.5:1 | one (`IN_2`) | Range −275°…+25° (sensor at +28°). Never send `GoHome`. |
| **Y** | 57D | 150:1 | two | **Max speed 25**: the gears slip above it, invisibly to the encoder. |
| **Z** | 42D | 150:1 | two | — |
| **A** | 42D | 48:1 | one | Passes through its own sensor. |
| **B** | 42D | 67.82:1 | both wrist tilt sensors | Wrist differential with C. |
| **C** | 42D | 67.82:1 | wrist roll sensor (once per turn) | ⚠️ Intermittent catch driving CW; can hunt while holding. |
| **Gripper** | Arduino + MCP2515 | — | — | CAN `0x07`, 100–118° band. |

Wrist: tilt and roll both move 2.324 real degrees per motor-scale degree (one gripper turn =
154.9 scale degrees).

**Known limits**

- Positions come from motor-side encoders: slip in a gear or belt is invisible. The model places the tip to ~0.1 mm, but the real error is likely mm to cm. AprilTag feedback is planned.
- `motion.py` (all joints moving together, used by `goto_xyz.py` by default) has been checked against the model but **not yet run on the arm**. Use `--sequential` for the tested one-joint-at-a-time path.
- The upstream ROS 2 driver and MoveIt demo **drive the real arm** with old offsets, wrong direction flags and no wrist differential. Don't execute from MoveIt yet.

---

## Repository layout

| Path | Contents |
|---|---|
| `ros2_package/arctos_can_control/` | Python tools: homing, safety, motion, RViz mirror, diagnostics (ROS 2 package). |
| `firmware/arctos_gripper/` | Gripper firmware (Arduino + MCP2515) and its [README](firmware/arctos_gripper/README.md). |
| `firmware/*.bin` | CANable adapter images (slcan and candlelight/gs_usb). |
| `docs/` | Engineering log, reference documents, bring-up guide. |
| `docs/data/` | Raw traces from the sessions, by date ([index](docs/data/README.md)). |
| `ros2_arctos/` | Submodule: upstream [`ros2_arctos`](https://github.com/cr0Kz/ros2_arctos) (URDF, MoveIt, driver). |
| `ros2_arctos_changes/` | This project's changes to the upstream URDF (base frame), as files and a patch. [README](ros2_arctos_changes/README.md) |
| `gui/` | Tkinter panel: bring the adapter up, enable/disable motors. |
| `legacy/` | An early standalone script, kept for history. |

---

## Documents

| Document | Purpose |
|---|---|
| [**Engineering_Log.pdf**](docs/Engineering_Log.pdf) | Dated record of every session, finding and correction. Calibration recipes and procedures are in its later sections and appendices. **Start here.** |
| [BRINGUP.md](docs/BRINGUP.md) | Bringing a new or rebuilt joint onto the bus: check, move, home, measure. |
| [Arctos_CAN_Interface.pdf](docs/Arctos_CAN_Interface.pdf) | The bus and the MKS protocol: commands, per-joint parameters, endstops, homing. |
| [BASIC_CAN_COMMANDS.pdf](docs/BASIC_CAN_COMMANDS.pdf) | Copy-paste terminal commands: bus up, query, zero, shut down. |
| [Nema_17_MKS42D_SOP.pdf](docs/Nema_17_MKS42D_SOP.pdf) / [Nema_23_MKS57D_SOP.pdf](docs/Nema_23_MKS57D_SOP.pdf) | Step-by-step bring-up of each driver type. |

---

## Tools

All in `ros2_package/arctos_can_control/arctos_can_control/`.

**Using the arm**

| Script | Purpose |
|---|---|
| `home_all.py` | Home every joint to the calibrated zero pose; asks before each joint. |
| `goto_xyz.py` | Move the gripper tip to x, y, z; `--down` for a straight-down gripper. |
| `motion.py` | Move several joints together, speeds scaled to finish at once. `python3 motion.py y +5 z -3` |
| `arm_safety.py` | The safety checks behind every guarded move. `status`, `check`, `accept`. |
| `joint_state_mirror.py` | Read-only: encoders to `/joint_states` for RViz. |
| `joint_move.py` | Move one joint: joint, direction, degrees. |
| `joint_pair_move.py` | Two joints at once (the B/C wrist), with a lag guard. |

**Calibration and endstops**

| Script | Purpose |
|---|---|
| `can_id_scan.py` | Read-only CAN ID discovery. Run first. |
| `joint_endstop_sweep.py` | Creep to a sensor and stop; `--backoff`, `--through`, `--unhomed`. |
| `joint_endstop_test.py`, `joint_io_watch.py` | Live read-only IO monitors. |
| `joint_calibrate.py` | Endstop-to-endstop travel at one speed. |
| `joint_roundtrip.py` | Out-and-back test across joints; reports return error. |

**Diagnostics** (from bring-up; documented in the log): `joint_endstop_dwell.py`,
`joint_io_diff.py`, `joint_magnet_probe.py`, `joint_dense_cycle.py`, `joint_hitch_period.py`,
`joint_reliability_test.py`, `joint_statistical_reliability_test.py`,
`joint_speed_limit_test.py`, `joint_long_move_monitor.py`, `joint_micro_move_test.py`,
`joint_unstick_move_test.py`, `joint_sweep_unstick_test.py`, and the earlier move
strategies `joint_stepped_move_test.py`, `joint_streamed_move_test.py`,
`joint_position_control_test.py`. `mks_driver.py`, `joint_control_node.py` and
`joint_state_publisher_node.py` are the ROS 2 driver library and nodes.

---

## Safety notes

- **Watch the arm.** The checks cover the arm, the gripper and the table plane, not the table edge, cables, held objects or people.
- **Gravity-loaded joints** (Y, Z, A, wrist) end moves with coils on. Disabling them lets the arm fall.
- **Stalls are a heat budget.** A stalled stepper holds full current with no airflow. Two motors have been overheated, both during diagnosis. Stop and let it cool.
- **Stop:** send `0xF7` to the joint (`cansend can0 00X#F7xx`, checksum = ID + 0xF7). Disabling the coils alone does not cancel a move in flight.

---

## Requirements

- Ubuntu 22.04, ROS 2 Humble (for the RViz mirror and the URDF)
- Python 3 with `python-can`, `numpy`, `scipy`; `can-utils`
- CANable 2 or another SocketCAN adapter
- For the gripper: `arduino-cli` (or the Arduino IDE) with `mcp_can` and `Servo`

**In a VM**, USB passthrough is a real source of trouble: the CANable has dropped off the bus,
re-enumerated to a different `ttyACM`, and stayed enumerated while passing no traffic.
