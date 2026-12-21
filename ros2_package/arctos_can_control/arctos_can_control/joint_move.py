#!/usr/bin/env python3
"""
joint_move.py

Move one joint a given number of degrees, in a named direction, safely.

    python3 joint_move.py z cw 15
    python3 joint_move.py x ccw 30
    python3 joint_move.py y cw 40 --speed 50

Three things to change: the joint, the direction, the distance. Everything
else -- CAN ID, gear ratio, which direction byte means clockwise, which IO bits
are real on that board -- is looked up from the table below, because every one of
those differs per joint and getting one wrong has cost this project real time.

Why a direction *name* rather than a byte. The direction byte does not transfer
between joints: 0x00 is clockwise on X and Z, counter-clockwise on Y and C. Each
mapping below was established by eye, on the machine. A joint whose mapping has
never been confirmed is marked None and this script refuses to move it rather
than guess, because a guess is a 50/50 chance of driving the wrong way.

Why the hardware type matters. On the 42D only IN_1 (bit 0) exists; bit 1 reads 0
permanently because there is no IN_2 to report. Treating that as a triggered
limit makes every 42D look like it is sitting on an endstop. The mask below keeps
each board's phantom bits out of the abort logic.

Safety, all of it on by default:
  * Endstop abort. Any watched input going low stops the move immediately.
    A limit already low at the start is ignored -- so you can back off one --
    but it re-arms the moment it reads high again.
  * Stall abort. A hard stop, a bind, or gears slipping to a halt moves no
    endstop bit and is otherwise invisible. If travel falls below 5% of the
    expected rate the move is stopped.
  * EMERGENCY_STOP before the coils are disabled. Disabling coils does NOT
    cancel an in-flight move -- measured on Joint X, a 5 deg move whose script
    exited at 0.5 deg completed the remaining 4.5 deg with nothing running.
    Only 0xF7 actually stops it.

What this script cannot tell you: whether the ARM moved. The encoder is on the
motor shaft, upstream of the reduction, so slipping gears produce a flawless
trace for an output going nowhere. Watch the joint, not the numbers.
"""
import argparse
import collections
import sys
import time

import can

import arm_safety as safety

ENCODER_CPR = 16384
MICROSTEPS_PER_REV = 3200.0
ACCEL = 2
STALL_WINDOW_S = 1.5
STALL_GRACE_S = 4.0            # minimum; scaled up at low speed, see stall_grace()
# A stall is the joint being UNABLE to move, not moving slowly. A stick-slip
# joint crawls while it builds torque and then surges -- Joint B covered 2554
# counts in a 5s window and was aborted as stalled, when it was simply working
# through a sticky spot. Abort only on essentially-zero movement; report slow
# movement instead of killing the move.
STALL_FRACTION = 0.01          # abort below this fraction of expected travel
CRAWL_FRACTION = 0.25          # note, but do not abort, below this
# Stop stall-checking once this fraction of the commanded distance is done. A
# move decelerates as it approaches target, so travel legitimately falls below
# the stall threshold near the end -- measured on Joint B, where 15 deg moves
# "stalled" at 13.7 deg with 201 counts against a 204 threshold. That is the
# deceleration ramp doing its job, not a fault.
STALL_SKIP_AFTER = 0.85


def stall_grace(speed):
    """How long to wait before stall-checking at all.

    The acceleration ramp is a fixed number of steps, so at low speed it takes
    proportionally longer in wall-clock time. A flat 4s grace fired the instant
    it expired on a speed-6 move that was still accelerating. Scale it.
    """
    return max(STALL_GRACE_S, STALL_GRACE_S * 25.0 / max(speed, 1))

# can_id, gear ratio, board, clockwise byte, remap enabled, max safe speed
# The clockwise byte is None where it has never been confirmed on the machine.
# max_speed is None where no limit has been measured; it is not a default, it
# means nobody has looked. Y's 25 is measured: its cycloidal gears slip above
# that, losing ~7 deg per traverse at 50 and ~20 deg at 150, and the slip is
# invisible in the encoder because it sits upstream of the reduction.
JOINTS = {
    "x": (0x01, 13.5,  "57D", 0x00, False, None),
    "y": (0x02, 150.0, "57D", 0x80, False, 25),    # gears slip above 25
    "z": (0x03, 150.0, "42D", 0x00, True,  None),  # remapped 2026-09-11
    "a": (0x04, 48.0,  "42D", 0x80, True,  None),  # cw = clockwise seen from A's motor looking toward the end effector (owner, 2026-12-21; was 0x00); remapped 10-23
    "b": (0x05, 67.82, "42D", 0x00, True,  None),  # cw confirmed by eye 2026-10-30
    "c": (0x06, 67.82, "42D", 0x80, True,  None),  # remapped 2026-09-03
}


def io_mask(board, remapped):
    """Which IO bits are real inputs, so phantom bits stay out of the aborts.

    A 57D has IN_1 and IN_2 both. A bare 42D has only IN_1, and bit 1 reads 0
    forever because there is no IN_2 to report -- reading that as a triggered
    limit makes every 42D look parked on an endstop. But once limit port remap
    is on, a 42D gains a second real input: IN_1 reports En and IN_2 reports
    Dir. So the mask follows the remap state, not the board type. Getting this
    wrong on a remapped 42D whose bit 0 happens to be low arms nothing at all
    and moves the joint with no endstop protection.
    """
    if board == "57D" or remapped:
        return 0b11
    return 0b01


def checksum(motor_id, data):
    return (motor_id + sum(data)) & 0xFF


def send(bus, motor_id, data):
    bus.send(can.Message(arbitration_id=motor_id,
                         data=data + [checksum(motor_id, data)],
                         is_extended_id=False))


def query(bus, motor_id, opcode, timeout=0.25):
    while bus.recv(timeout=0.0) is not None:
        pass
    send(bus, motor_id, [opcode])
    end = time.time() + timeout
    while time.time() < end:
        r = bus.recv(timeout=max(0.0, end - time.time()))
        if r is not None and r.arbitration_id == motor_id and r.data[0] == opcode:
            if len(r.data) == 3:
                return r.data[1]
            if len(r.data) == 8:
                return int.from_bytes(r.data[1:7], "big", signed=True)
    return None


def main():
    ap = argparse.ArgumentParser(
        description="Move one Arctos joint a given distance, with endstop and stall aborts.")
    ap.add_argument("joint", choices=sorted(JOINTS), help="which joint")
    ap.add_argument("direction", choices=["cw", "ccw"], help="clockwise or counter-clockwise")
    ap.add_argument("degrees", type=float, help="joint degrees to travel")
    ap.add_argument("--speed", type=int, default=25,
                    help="motor rpm (default 25). Joint Y's gears slip above 25.")
    ap.add_argument("--channel", default="can0")
    ap.add_argument("--dry-run", action="store_true", help="print the frame, send nothing")
    ap.add_argument("--stall-window", type=float, default=None, metavar="SECONDS",
                    help="how long with no movement before calling it a stall. Default "
                         "1.5s. A stick-slip joint jams, builds torque and breaks free -- "
                         "Joint B sticks for ~2.9s then surges and completes, so 1.5s "
                         "aborts it mid-stick. Use 4-5 for a gritty mesh.")
    ap.add_argument("--leave-coils", choices=["on", "off"], default="off",
                    help="coil state when the move ends (default off). Use 'on' for a "
                         "gravity-loaded joint on an assembled arm: disabling the coils "
                         "lets it fall. Use 'off' for a bare motor or a joint that holds "
                         "its own position.")
    ap.add_argument("--assume-cw", type=lambda x: int(x, 0), default=None, metavar="BYTE",
                    help="bootstrap a joint with no confirmed mapping: treat this byte "
                         "(0x00 or 0x80) as clockwise for this run. Watch the joint, then "
                         "record the real value in the JOINTS table.")
    ap.add_argument("--unhomed", action="store_true",
                    help="skip arm_safety's limit and collision checks. Only for homing and "
                         "calibration, when the encoder counts mean nothing yet. Endstop and "
                         "stall aborts still apply.")
    args = ap.parse_args()
    if args.assume_cw is not None and not args.unhomed:
        sys.exit("--assume-cw means the direction is unverified, so arm_safety cannot predict "
                 "where the joint goes. Add --unhomed, and watch the arm.")

    can_id, gear, board, cw_byte, remapped, max_speed = JOINTS[args.joint]
    if args.assume_cw is not None:
        if args.assume_cw not in (0x00, 0x80):
            sys.exit("--assume-cw must be 0x00 or 0x80")
        cw_byte = args.assume_cw
        print(f"*** BOOTSTRAP: assuming 0x{cw_byte:02X} is clockwise on "
              f"{args.joint.upper()}. This is UNVERIFIED.")
        print("*** Watch the joint. If it turns the other way, the clockwise byte is "
              f"0x{cw_byte ^ 0x80:02X}.")
        print("*** Record the confirmed value in the JOINTS table before relying on it.\n")
    elif cw_byte is None:
        sys.exit(f"Joint {args.joint.upper()} has no confirmed direction mapping.\n"
                 f"Move it once and watch which way it turns:\n"
                 f"    joint_move.py {args.joint} cw <deg> --assume-cw 0x00\n"
                 f"then put the confirmed clockwise byte in the JOINTS table.\n"
                 f"Refusing to guess.")
    direction = cw_byte if args.direction == "cw" else (cw_byte ^ 0x80)

    if args.degrees <= 0:
        sys.exit("degrees must be positive -- use the direction argument to reverse")

    if max_speed is not None and args.speed > max_speed:
        print(f"*** speed {args.speed} exceeds joint {args.joint.upper()}'s measured safe "
              f"maximum of {max_speed}; clamping to {max_speed}.")
        print(f"*** Above it the gears slip, and the encoder cannot see that happen.")
        args.speed = max_speed

    stall_window = args.stall_window if args.stall_window else STALL_WINDOW_S
    mask = io_mask(board, remapped)
    counts_per_joint_deg = gear * ENCODER_CPR / 360.0
    motor_rev = args.degrees * gear / 360.0
    pulses = round(motor_rev * MICROSTEPS_PER_REV)
    expected_s = motor_rev / args.speed * 60.0
    stall_min = max(200, int(args.speed / 60.0 * ENCODER_CPR * stall_window * STALL_FRACTION))

    frame = [0xFD, direction + ((args.speed >> 8) & 0x0F), args.speed & 0xFF, ACCEL,
             (pulses >> 16) & 0xFF, (pulses >> 8) & 0xFF, pulses & 0xFF]

    print(f"joint {args.joint.upper()}  CAN 0x{can_id:02X}  {board}  {gear}:1"
          f"{'  (limit port remap ON)' if remapped else ''}")
    print(f"{args.degrees} deg {args.direction} = {motor_rev:.3f} motor rev = {pulses} pulses "
          f"at speed {args.speed}  (~{expected_s:.0f}s)")
    print(f"direction byte 0x{direction:02X}   watching IO bits "
          f"{[b for b in (0, 1) if (mask >> b) & 1]}")

    if args.dry_run:
        print("DRY RUN -- nothing sent.")
        print(f"  cansend {args.channel} {can_id:03X}#"
              + "".join(f"{b:02X}" for b in frame + [checksum(can_id, frame)]))
        return

    bus = can.interface.Bus(channel=args.channel, interface="socketcan")
    stopped_by = "bound reached"
    trusted = False
    raw_start = None
    try:
        delta = safety.signed_counts(args.joint, args.direction,
                                     pulses * ENCODER_CPR / MICROSTEPS_PER_REV / counts_per_joint_deg)
        try:
            raw_start, _ = safety.guard_move(bus, query, {args.joint: delta},
                                             allow_untrusted=args.unhomed)
        except safety.Unsafe as e:
            stopped_by = "refused by arm_safety"
            sys.exit(f"*** REFUSED by arm_safety: {e}")
        trusted = not args.unhomed
        if args.unhomed:
            print("*** --unhomed: NO limit, surface or self-collision checks on this move. "
                  "Watch the arm.")
        p0 = query(bus, can_id, 0x31)
        io0 = query(bus, can_id, 0x34)
        if p0 is None or io0 is None:
            sys.exit(f"No reply from 0x{can_id:02X}. Powered? On the bus? Run can_id_scan.py.")
        armed = io0 & mask
        print(f"start raw={p0}  io=0x{io0:02X}")
        if armed != mask:
            print(f"  note: input(s) {[b for b in (0,1) if (mask>>b)&1 and not (armed>>b)&1]} "
                  f"already low -- ignored until they read high again")

        send(bus, can_id, [0xF3, 0x01])
        time.sleep(0.3)
        send(bus, can_id, frame)

        hist = collections.deque()
        t0 = last_print = time.time()
        last_crawl_note = 0.0
        while time.time() - t0 < expected_s + 30:
            io = query(bus, can_id, 0x34)
            pos = query(bus, can_id, 0x31)
            now = time.time()
            if io is None or pos is None:
                continue
            travelled = (pos - p0) / counts_per_joint_deg

            if trusted:
                live = dict(raw_start)
                live[args.joint] = pos
                why = safety.live_limit_problem(live, raw_start)
                if why:
                    send(bus, can_id, [0xF7])
                    print(f"\n*** SOFT LIMIT: {why} -- stopped")
                    stopped_by = "soft limit"
                    break

            armed |= (io & mask)                       # re-arm once an input reads high
            newly_low = armed & ~io & mask
            if newly_low:
                send(bus, can_id, [0xF7])
                bit = 0 if newly_low & 1 else 1
                print(f"\n*** ENDSTOP IN_{bit + 1} at {now - t0:.1f}s "
                      f"-- io=0x{io:02X}, travelled {travelled:+.3f} deg, raw={pos}")
                stopped_by = f"endstop IN_{bit + 1}"
                break

            hist.append((now, pos))
            while hist and now - hist[0][0] > stall_window:
                hist.popleft()
            moved_in_window = abs(pos - hist[0][1]) if hist else 0
            expected_window = args.speed / 60.0 * ENCODER_CPR * stall_window
            if (now - t0 > stall_grace(args.speed) and len(hist) > 5
                    and stall_min <= moved_in_window < expected_window * CRAWL_FRACTION
                    and now - last_crawl_note > 4.0):
                print(f"  ... crawling: {moved_in_window} counts in {stall_window:g}s "
                      f"({100*moved_in_window/expected_window:.0f}% of commanded) -- "
                      f"sticky, not stalled", flush=True)
                last_crawl_note = now
            target_counts = pulses * ENCODER_CPR / MICROSTEPS_PER_REV
            nearly_there = abs(pos - p0) >= target_counts * STALL_SKIP_AFTER
            if (now - t0 > stall_grace(args.speed) and len(hist) > 5
                    and not nearly_there
                    and abs(pos - hist[0][1]) < stall_min):
                send(bus, can_id, [0xF7])
                print(f"\n*** STALL at {now - t0:.1f}s -- {abs(pos - hist[0][1])} counts in "
                      f"{now - hist[0][0]:.1f}s. Hard stop, bind, or slipping to a halt.")
                print(f"    travelled {travelled:+.3f} deg, raw={pos}")
                stopped_by = "stall"
                break

            if now - last_print > 5.0:
                print(f"  t={now - t0:5.1f}s  {travelled:+8.3f} deg  io=0x{io:02X}", flush=True)
                last_print = now
            if abs(pos - p0) >= pulses * ENCODER_CPR / MICROSTEPS_PER_REV - 300:
                # Within 300 counts of target, but NOT there yet. Declaring
                # arrival here and exiting sends 0xF7, which cancels the last
                # sliver of the move -- measured on Joint A as a fixed 0.129 deg
                # shortfall on both a 4 deg and a 180 deg move, matching the 300
                # count threshold exactly. Negligible once, but ten short moves
                # lose over a degree. So wait for the driver to stop moving.
                settle_last, settle_still = pos, 0
                while time.time() - t0 < expected_s + 30:
                    time.sleep(0.2)
                    now_pos = query(bus, can_id, 0x31)
                    if now_pos is None:
                        continue
                    if abs(now_pos - settle_last) < 5:
                        settle_still += 1
                        if settle_still >= 3:
                            break
                    else:
                        settle_still = 0
                    settle_last = now_pos
                final = query(bus, can_id, 0x31)
                if final is not None:
                    pos = final
                print(f"  arrived: {(pos - p0) / counts_per_joint_deg:+.3f} deg")
                break
    finally:
        # EMERGENCY_STOP first: a coil disable does NOT cancel a move in flight.
        send(bus, can_id, [0xF7])
        time.sleep(0.1)
        # On an assembled arm a gravity-loaded joint FALLS when its coils are
        # disabled. That was harmless on a bare motor and is not harmless now,
        # so the caller chooses.
        hold = args.leave_coils == "on"
        send(bus, can_id, [0xF3, 0x01 if hold else 0x00])
        # The driver may have stopped answering -- lost power, tripped supply,
        # pulled connector. The stop and the coil disable above have already gone
        # out; this is only reporting, so it must never raise and prevent the
        # bus being shut down cleanly.
        end_pos = query(bus, can_id, 0x31)
        end_io = query(bus, can_id, 0x34)
        pos_s = str(end_pos) if end_pos is not None else "no reply"
        io_s = f"0x{end_io:02X}" if end_io is not None else "no reply"
        print(f"\nfinal raw={pos_s}  io={io_s}  ({stopped_by}).  "
              f"coils {'LEFT ON (holding)' if hold else 'disabled'}")
        if trusted:
            safety.after_move(bus, query, f"joint_move {args.joint} {args.direction} {args.degrees}", True)
        if end_pos is None or end_io is None:
            print("  WARNING: the driver stopped answering. Zero bus-errors with total\n"
                  "  silence means it lost power rather than the bus failing -- check the\n"
                  "  supply, and whether it tripped because the joint met a hard stop.")
        bus.shutdown()


if __name__ == "__main__":
    main()
