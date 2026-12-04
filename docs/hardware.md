# Hardware and Wiring

One FPGA board runs the whole loop: it reads one ultrasonic sensor and drives one servo, which tilts an acrylic beam carrying a light ball.

## Parts list

| Item | Role | Key spec |
|---|---|---|
| Digilent Nexys A7-100T | Controller (Artix-7 FPGA) | 100 MHz clock, 16 switches, 8-digit 7-segment display |
| HC-SR04 ultrasonic sensor | Position sensor | Mounted at the right end of the beam; 10 µs trigger, echo width = round-trip time |
| Hobby servo | Actuator | 1–2 ms pulse every 20 ms; our design limits it to 1.2–1.8 ms |
| Acrylic U-channel beam | Plant structure | 22 in usable travel, pivot support, push rod to the servo horn |
| Plastic ball | Controlled object | About 7 g |

> _TODO: add photos of the rig to `docs/media/` and link them here._

## Pin map

From [`constraints/Nexys-A7-100T.xdc`](../constraints/Nexys-A7-100T.xdc). All pins are LVCMOS33 except `sw[8]` and `sw[9]`, which are LVCMOS18 on this board.

| Port | Direction | Board location | FPGA pin | Connected to |
|---|---|---|---|---|
| `clk100` | in | 100 MHz oscillator | E3 | – |
| `sw[15:0]` | in | Slide switches SW0–SW15 | J15 … V10 | Operator |
| `PWM` | out | Pmod **JA1** | C17 | Servo signal wire |
| `TestA2` | out | Pmod **JA2** | D18 | Oscilloscope (filtered echo) |
| `Echo` | in | Pmod **JB1** | D14 | HC-SR04 Echo |
| `Trig` | out | Pmod **JB2** | F16 | HC-SR04 Trig |
| `red1` | out | RGB LED16, red | N15 | Status: ball short of the target |
| `seg[7:0]` | out | 7-segment cathodes CA–CG, DP | T10 … H15 | Display |
| `disp[7:0]` | out | 7-segment anodes AN0–AN7 | J17 … U13 | Display |

## Wiring notes

- **Servo power:** run the servo from its own 5 V supply, not the Pmod 3.3 V pin, and tie that supply's ground to the board's ground. The 3.3 V PWM signal is enough to drive a standard hobby servo.
- **HC-SR04 Echo level:** the sensor's Echo output is 5 V. The Artix-7 I/O is 3.3 V, so use a resistor divider or level shifter on Echo. _TODO: note what we actually used._
- **Sensor placement:** the sensor sits at the right end of the beam and looks down the channel. Distance is measured from the sensor face, so the set point of 12.80 in is measured from that end.

## Constraint file note

The XDC is the Digilent master file with the unused lines commented out. Two `set_false_path` lines at the bottom (`Inst_Audio/...` and `*SyncAsync*`) come from a Digilent demo and point to cells that do not exist in this design. Vivado reports them as critical warnings; they are harmless but can be commented out.
