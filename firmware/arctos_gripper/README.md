# Arctos gripper firmware

`arctos_gripper.ino`: a hobby-servo gripper as a CAN node (ID `0x07`, replies on `0x17`).

```
PC -> CANable -> CAN bus -> MCP2515 -> SPI -> Arduino -> PWM -> servo
```

The MCP2515 is a CAN *controller*, not a microcontroller: it has no program of its own
and cannot transmit unaided. The Arduino is the piece that makes it a node, and it is
**not** connected to the PC in normal operation — USB is only for flashing.

```bash
cansend can0 007#02        # query position
cansend can0 007#0168      # set 104 degrees
cansend can0 007#03        # close
cansend can0 007#04        # open
candump can0               # replies arrive on 0x17, ending A5
```

Before flashing, set `MCP_CRYSTAL` to match the crystal can on your module (8 or
16 MHz). A mismatch produces no error — just a bitrate that is not 500 kbit/s and a
node that is silent or corrupts the bus. Most MCP2515 breakouts also carry their own
120 Ω terminator; check the 60 Ω reading after wiring it in.

**The travel limits in that sketch are measured, not nominal.** Commanding the servo
onto its mechanical stop was shown to take the node off the bus completely: 20 queries
parked clear of the stop returned 100%, parked on it returned 0%, and the command to
back off could not get through. A stalled servo holds full stall current, which sags
the shared 5 V rail the ATmega and MCP2515 both run from.

## Commands

| Byte 0 | Data | Meaning |
|---|---|---|
| `0x01` | angle | set an angle; clamped to the measured band 100–118° |
| `0x02` | — | query |
| `0x03` | — | close: go to 100°, then rest at 103° |
| `0x04` | — | open: 118° |

Every command is answered on `0x17` with `[0x01, angle, 0xA5]`.

