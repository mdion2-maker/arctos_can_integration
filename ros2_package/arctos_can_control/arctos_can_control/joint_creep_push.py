#!/usr/bin/env python3
"""Creep Joint C (0x06) clockwise in 0.5 deg steps at speed 5, logging every sample.
On a stall (no motion for 1 s), try up to three 0.5 deg pushes, each ended by
1.5 s without motion. Stops after three failed pushes. 0xF7 and coils off on exit.
Current is never changed.

    python3 joint_creep_push.py out.csv

Used on 2026-12-04 to locate C's belt-on CW stop (Engineering Log).
"""
import can, csv, sys, time, signal
ID=6; CW=0x80; GEAR=67.82; CPR=16384; CPD=GEAR*CPR/360
bus=can.interface.Bus(channel="can0", interface="socketcan")
def send(d): bus.send(can.Message(arbitration_id=ID,data=d+[(ID+sum(d))&0xFF],is_extended_id=False))
def q(op,t=0.05):
    while bus.recv(0) is not None: pass
    send([op]); end=time.time()+t
    while time.time()<end:
        r=bus.recv(max(0,end-time.time()))
        if r is not None and r.arbitration_id==ID and r.data[0]==op:
            if len(r.data)==8: return int.from_bytes(r.data[1:7],"big",signed=True)
            if len(r.data)==6: return int.from_bytes(r.data[1:5],"big",signed=True)
            if len(r.data)==3: return r.data[1]
    return None
def stop(*_):
    send([0xF7]); time.sleep(0.05); send([0xF7]); print("*** 0xF7",flush=True); raise SystemExit(1)
signal.signal(signal.SIGINT,stop); signal.signal(signal.SIGTERM,stop)
f=open(sys.argv[1],"w",newline=""); w=csv.writer(f); w.writerow(["t","phase","raw","shaft_err"]); t0=time.time()
def move(phase,cw,deg,speed,stall_s):
    send([0xF3,1]); time.sleep(0.2)
    pulses=round(deg*GEAR/360*3200); tgt=pulses*CPR/3200
    p0=q(0x31,0.25); d=CW if cw else CW^0x80
    send([0xFD,d,speed,2,(pulses>>16)&255,(pulses>>8)&255,pulses&255]); ts=time.time(); hist=[]
    while True:
        now=time.time(); raw=q(0x31); err=q(0x39)
        if raw is None: continue
        w.writerow([f"{now-t0:.4f}",phase,raw,err]); hist.append((now,raw))
        if abs(raw-p0)>=tgt-30: return raw,True
        k=len(hist)-1
        while k>0 and now-hist[k][0]<stall_s: k-=1
        if now-ts>1.0 and now-hist[k][0]>=stall_s and abs(raw-hist[k][1])<20:
            send([0xF7]); time.sleep(0.1); return raw,False
        if now-ts>15: send([0xF7]); time.sleep(0.1); return raw,False
try:
    io=q(0x34,0.25); start=q(0x31,0.25); print(f"start raw={start} io=0x{io:02X}",flush=True)
    for i in range(10):
        r0=q(0x31,0.25); raw,ok=move(f"step{i+1}",True,0.5,5,1.0)
        print(f"step {i+1}: raw {r0} -> {raw}  moved {(r0-raw)/CPD:.3f} deg  {'ok' if ok else 'STALL'}",flush=True)
        if not ok:
            for j in range(3):
                r0=q(0x31,0.25); raw,ok=move(f"step{i+1}push{j+1}",True,0.5,5,1.5)
                print(f"  push {j+1}: raw {r0} -> {raw}  moved {(r0-raw)/CPD:.3f} deg  {'THROUGH' if ok else 'STALL'}",flush=True)
                if ok: break
            if not ok: print("*** not through after 3 pushes, stopping",flush=True); break
finally:
    send([0xF7]); time.sleep(0.05); send([0xF3,0]); f.close(); bus.shutdown(); print("coils off",flush=True)
