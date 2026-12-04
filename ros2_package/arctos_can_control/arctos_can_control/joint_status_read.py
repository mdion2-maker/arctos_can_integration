#!/usr/bin/env python3
"""Read-only status of one MKS joint: encoder, enable, protection, error, IO,
and driver settings via the 0x00 <code> read-back. No motion, no coil change.

    python3 joint_status_read.py 6
"""
import can, sys, time
mid = int(sys.argv[1], 0) if len(sys.argv) > 1 else 6
bus = can.interface.Bus(channel="can0", interface="socketcan")
def q(data, t=0.3):
    while bus.recv(0): pass
    bus.send(can.Message(arbitration_id=mid, data=data+[(mid+sum(data))&0xFF], is_extended_id=False))
    end = time.time()+t
    while time.time() < end:
        m = bus.recv(end-time.time())
        if m and m.arbitration_id == mid:
            d = list(m.data); ok = (mid+sum(d[:-1]))&0xFF == d[-1]
            return d, ok
    return None, None
for name, data in [("encoder 31",[0x31]),("enable 3A",[0x3A]),("protect 3E",[0x3E]),("error 39",[0x39]),("io 34",[0x34]),
                   ("mode 00 82",[0,0x82]),("current 00 83",[0,0x83]),("hold 00 9B",[0,0x9B]),("microstep 00 84",[0,0x84]),
                   ("stallprot 00 88",[0,0x88]),("remap 00 9E",[0,0x9E])]:
    d, ok = q(data)
    extra = ""
    if d and name.startswith("encoder"):
        raw = int.from_bytes(bytes(d[1:7]), "big", signed=True); extra = f"raw={raw}"
    if d and name.startswith("current") and len(d) >= 4: extra = f"{(d[1]<<8)|d[2]} mA"
    print(f"{name:16s} {' '.join(f'{b:02X}' for b in d) if d else 'NO REPLY':28s} crc={'OK' if ok else ok} {extra}")
bus.shutdown()
