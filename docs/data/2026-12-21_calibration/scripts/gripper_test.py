import can, time
b=can.interface.Bus(channel="can0",interface="socketcan")
def cmd(data,label,wait=1.5):
    while b.recv(0): pass
    b.send(can.Message(arbitration_id=0x07,data=data,is_extended_id=False))
    t0=time.time(); rep=None
    while time.time()-t0<wait:
        r=b.recv(0.05)
        if r and r.arbitration_id==0x17 and len(r.data)>=3 and r.data[2]==0xA5: rep=r.data.hex() if rep is None else rep
    print(f"{label:22s} sent {bytes(data).hex():6s} reply {rep}  " + (f"angle={int(rep[2:4],16)}" if rep else "NO REPLY"), flush=True)
cmd([0x02],"query")
cmd([0x04],"open",2.0);  cmd([0x02],"query after open")
cmd([0x03],"close",2.5); cmd([0x02],"query after close")
cmd([0x01,109],"set 109",2.0); cmd([0x02],"query after set 109")
b.shutdown()
