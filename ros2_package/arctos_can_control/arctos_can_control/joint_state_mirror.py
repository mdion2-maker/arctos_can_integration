#!/usr/bin/env python3
"""Mirror the real arm in RViz: read the encoders, publish /joint_states. Read-only.

    source /opt/ros/humble/setup.bash
    python3 joint_state_mirror.py                 # 10 Hz
    python3 joint_state_mirror.py --flip y b      # reverse those joints' signs

It sends only queries (0x31 position, and 0x02 to the gripper); it never enables
coils or commands motion, so it is safe to run while other scripts move the arm.
Their replies are not consumed: every SocketCAN socket gets its own copy of each frame.

Angles are relative to the zeros set with 0x92 (home_all.py, or the 2026-12-21
calibration). Before homing, after a power-up, the encoders read 0 wherever the
arm sits, so the model will be wrong until the arm is homed.

Wrist: B and C drive a differential. From the 2026-12-21 paired runs:
    tilt (both motors the same way) moves B and C raw counts in opposite signs,
    roll (motors opposite ways) moves them in the same sign,
so  tilt_counts = (B - C) / 2  and  roll_counts = (B + C) / 2,
both on the 67.82 scale (3086.6 counts per degree). Both are 360 / 154.9 = 2.324
real degrees per scale degree (one gripper turn is 154.9 scale degrees; tilt was
found to share the ratio on 2026-12-21). The mapping is arm_safety.raw_to_q.

SIGN was checked joint by joint on 2026-12-21 by moving each a few degrees
and watching RViz, then fix it with --flip (and update SIGN).
"""
import argparse
import math
import time

import can
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

import arm_safety

CPR = 16384
GEAR = {"x": 13.5, "y": 150.0, "z": 150.0, "a": 48.0, "w": 67.82}
IDS = {"x": 0x01, "y": 0x02, "z": 0x03, "a": 0x04, "b": 0x05, "c": 0x06}
ROLL_PER_SCALE_DEG = 360.0 / 154.9
SIGN = dict(arm_safety.SIGN)   # one source: arm_safety.SIGN (checked by eye against RViz 2026-12-21)
GRIP_ID, GRIP_REPLY = 0x07, 0x17
GRIP_CLOSED, GRIP_OPEN, JAW_MAX = 100, 118, 0.015          # servo deg -> jaw metres


def cpd(g):
    return g * CPR / 360.0


class Mirror(Node):
    def __init__(self, rate, flips):
        super().__init__("joint_state_mirror")
        self.sign = dict(SIGN)
        for f in flips:
            self.sign[f] *= -1
        self.bus = can.interface.Bus(channel="can0", interface="socketcan")
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.raw = {k: None for k in IDS}
        self.jaw = 0.0
        self.n = 0
        self.last_warn = 0.0
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f"mirroring at {rate} Hz, signs {self.sign}")

    def poll(self):
        while self.bus.recv(0.0) is not None:
            pass
        for k, i in IDS.items():
            self.bus.send(can.Message(arbitration_id=i, data=[0x31, (i + 0x31) & 0xFF],
                                      is_extended_id=False))
        ask_grip = self.n % 5 == 0
        if ask_grip:
            self.bus.send(can.Message(arbitration_id=GRIP_ID, data=[0x02], is_extended_id=False))
        got = set()
        end = time.time() + 0.04
        while time.time() < end and len(got) < len(IDS) + (1 if ask_grip else 0):
            r = self.bus.recv(max(0.0, end - time.time()))
            if r is None:
                continue
            if r.arbitration_id == GRIP_REPLY and len(r.data) >= 3 and r.data[2] == 0xA5:
                ang = r.data[1]
                self.jaw = max(0.0, min(JAW_MAX, (ang - GRIP_CLOSED) / (GRIP_OPEN - GRIP_CLOSED) * JAW_MAX))
                got.add("g")
                continue
            for k, i in IDS.items():
                if r.arbitration_id == i and len(r.data) == 8 and r.data[0] == 0x31:
                    self.raw[k] = int.from_bytes(r.data[1:7], "big", signed=True)
                    got.add(k)
        missing = [k for k in IDS if k not in got]
        if missing and time.time() - self.last_warn > 5:
            self.get_logger().warn(f"no reply from {missing} (holding last value)")
            self.last_warn = time.time()

    def tick(self):
        self.poll()
        self.n += 1
        if any(v is None for v in self.raw.values()):
            return
        # One mapping for the mirror and the safety checks: arm_safety.raw_to_q.
        qd = arm_safety.raw_to_q(self.raw)
        flip = {k: (self.sign[k] * arm_safety.SIGN[k]) for k in arm_safety.SIGN}   # --flip only
        deg = {k: flip[k] * qd[k] for k in ("x", "y", "z", "a")}
        tilt = flip["tilt"] * qd["tilt"]
        roll = flip["roll"] * qd["roll"]
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = ["X_joint", "Y_joint", "Z_joint", "A_joint", "B_joint", "C_joint",
                  "Left_jaw_joint", "Right_jaw_joint"]
        m.position = [math.radians(deg["x"]), math.radians(deg["y"]), math.radians(deg["z"]),
                      math.radians(deg["a"]), math.radians(tilt), math.radians(roll),
                      self.jaw, self.jaw]
        self.pub.publish(m)
        if self.n % 20 == 0:
            self.get_logger().info(
                "X %.1f  Y %.1f  Z %.1f  A %.1f  tilt %.1f  roll %.1f  jaw %.1f mm"
                % (deg["x"], deg["y"], deg["z"], deg["a"], tilt, roll, self.jaw * 1000))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--flip", nargs="*", default=[], choices=list(SIGN))
    a = ap.parse_args()
    rclpy.init()
    node = Mirror(a.rate, a.flip)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.bus.shutdown()


if __name__ == "__main__":
    main()
