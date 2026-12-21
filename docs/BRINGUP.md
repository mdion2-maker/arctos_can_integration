# Bringing up a joint from scratch

How each joint of this arm was first brought onto the bus, checked, moved, homed and
measured. Use it for a new or rebuilt joint. For day-to-day use of an arm that is already
calibrated, see the [README](../README.md#quick-start).

`.../` below is short for `ros2_package/arctos_can_control/arctos_can_control/`.

These steps use `joint_move.py` without the safety layer's trusted positions: on a joint that
isn't homed yet, add `--unhomed` and watch the arm.

## 1. Bring the CAN interface up

```bash
sudo pkill slcand
sudo ip link delete can0 2>/dev/null
sudo slcand -o -c -s6 /dev/serial/by-id/usb-Openlight_Labs_CANable2* can0
sudo ip link set can0 txqueuelen 1000
sudo ip link set up can0
ip -br link show can0          # expect: can0  UP
```

This must be redone every time the adapter is replugged or re-enumerates — `slcand`
does not restart itself.

## 2. Check the bus is quiet, then find what is on it

```bash
candump can0                   # with nothing transmitting, expect ZERO frames
python3 ros2_package/arctos_can_control/arctos_can_control/can_id_scan.py
```

**A flood of frames here means a termination fault, not a broken driver.** The bus
needs exactly two 120 Ω terminators, one at each physical end. Three makes a node
answer its own reflections at ~1,500 frames/second and takes the whole bus down. With
power off, `CAN_H` to `CAN_L` should read **60 Ω** — 40 Ω means one too many.

Never trust a config file or a DIP switch for a CAN ID. Every session in this project
found at least one mismatch between what was assumed and what actually answered.

## 3. Check a joint's health before moving it

```bash
python3 .../joint_reliability_test.py --can-id 0x01 --gear-ratio 13.5
python3 .../joint_endstop_test.py --can-id 0x01
```

Both are read-only. The second watches the IO byte while you pass a magnet by hand —
do this before relying on any endstop.

**On a 42D, if the sensor LED lights but `0x34` never changes, the limit port remap is
not enabled.** Send `9E 01`. This has caught two joints with an identical signature.
`EndLimit` is *not* the missing piece — it governs whether the driver acts on a limit,
not whether the pin is readable.

## 4. Move it

```bash
python3 .../joint_move.py z cw 15
python3 .../joint_move.py x ccw 30 --speed 10
python3 .../joint_move.py y cw 40 --dry-run
```

Three things to change: **joint, direction, distance.** Everything else — CAN ID, gear
ratio, which byte is clockwise, which IO bits are real, the safe speed ceiling — comes
from a table in the script, because each differs per joint and each has cost a session
when got wrong. A joint whose direction has never been confirmed by eye is **refused**
rather than guessed at.

Endstop and stall aborts are on by default. Two flags matter on a real arm:

| Flag | When |
|---|---|
| `--leave-coils on` | Any **gravity-loaded** joint. Disabling the coils lets it fall. |
| `--stall-window 5` | A **sticky** joint. Joint B jams for ~2.9 s, builds torque and breaks free; the default 1.5 s patience aborts it mid-stick and reports a stall that isn't one. |

**A stall means the joint cannot move, not that it is moving slowly.** Crawling is
reported and the move continues. If a joint "stalls" partway through every move, suspect
the detector before the mechanism.

For a joint whose direction has never been confirmed, `--assume-cw 0x00` moves it once
under a stated assumption so you can watch which way it turns — then record the real
value in the script's table.

## 5. Home it

Search for the limit, step clear of its detection zone, then zero:

```bash
python3 .../joint_move.py x cw 200          # watch for the endstop abort
python3 .../joint_move.py x cw 30           # step clear of the detection zone
cansend can0 001#9293                       # SET_AXIS_ZERO
```

**Do not use `GoHome` (`0x91`) on this arm.** Its direction lives in `Hm_Dir`, which
cannot be read back, and the manual says the motor runs until it hits the switch — so
if it runs the wrong way, or the watched input has no sensor, nothing stops it.

A homed zero **does not survive a power cycle.** The encoder counter resets at
power-up, so a joint reading `0` is not necessarily at home.

## 6. Measure its travel

```bash
python3 .../joint_calibrate.py z
python3 .../joint_calibrate.py z            # again -- one figure is not a result
```

Both limits are approached at the **same speed**, because approach speed biases the
trigger position from both ends at once and inflates the result. Run it twice: two runs
agreeing closely means the number is real. Joint Y measured 178.6° at speed 150, 165.5°
at 50, and 158.2° twice at 25 — the gears were slipping, and only the slowest pair
agreed.

## 7. Check the whole arm

```bash
python3 .../joint_roundtrip.py 45
python3 .../joint_roundtrip.py 10 --joints x,z
```

Each joint goes out and back; the report is how far from its start it finished. Joints
not on the bus, or without a confirmed direction, are skipped rather than failed.

---

## The thing that will mislead you most

**The encoder is on the motor shaft, upstream of the reduction.** Slipping gears produce
a flawless trace — delivered counts matching commanded to a fraction of a percent — for
an output that is going nowhere. Slip also *unloads* the motor, so no stall, torque or
position-error heuristic fires. The telemetry looks its best exactly when the drivetrain
has stopped transmitting.

This cost a full session on Joint Y: 150° of searching for an endstop that the arm never
approached, while every number on the bus looked perfect.

**No motion result here means anything without an observation of the output** — an
endstop trip, a physical reference, or somebody watching.

## The thing most likely to damage hardware

**Count stalls as a heat budget.** A stalled stepper holds full current while doing no
work and generates no airflow, so it heats far faster than a joint that is actually
moving. Two motors have been overheated in this project, **both during diagnosis rather
than during use** — a session that keeps re-commanding a joint that will not move is the
dangerous case, not a long run of successful moves.

If a joint stalls repeatedly, stop and let it cool. Nothing is lost by pausing.
