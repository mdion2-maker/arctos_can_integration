#!/usr/bin/env python3
"""Read-only: poll one joint's IO byte (0x34) and print every change, including NO REPLY.

    python3 joint_io_watch.py 0x05 300      # CAN ID, seconds

Unlike joint_endstop_test.py, this keeps running if the driver drops off the bus
(a power cut) and prints when it does and when it comes back, so a hand test
done while the supply was off can't be mistaken for a dead sensor.

Caution: socketcan loops frames back to other sockets on the same host. If
another script queries the same joint while this runs, its 0x34 query frame can
appear here as a bogus IO value (2026-12-21: a query's checksum byte 0x3A showed
up as "IO 0x3A"). Don't query the watched joint from elsewhere during a watch.
"""
import sys
import time

import can

J = int(sys.argv[1], 0)
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
bus = can.interface.Bus(channel="can0", interface="socketcan")


def q(op, t=0.05):
    while bus.recv(0) is not None:
        pass
    bus.send(can.Message(arbitration_id=J, data=[op, (J + op) & 0xFF], is_extended_id=False))
    end = time.time() + t
    while time.time() < end:
        r = bus.recv(end - time.time())
        if r and r.arbitration_id == J and r.data[0] == op and len(r.data) == 3:
            return r.data[1]


t0 = time.time()
last = "start"
n = 0
try:
    while time.time() - t0 < SECS:
        v = q(0x34)
        s = f"0x{v:02X}" if v is not None else "NO REPLY"
        n += 1
        if s != last:
            print(f"{time.time() - t0:7.2f}s  IO {s}", flush=True)
            last = s
        time.sleep(0.02)
except KeyboardInterrupt:
    pass
finally:
    print(f"done, {n} polls", flush=True)
    bus.shutdown()
