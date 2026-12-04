# Ball-and-Beam Position Control on an FPGA

**UTSA ECE · Digital Systems Design · Fall 2026 · Group 8**

A closed-loop ball-and-beam controller written entirely in synthesizable Verilog and running on a Digilent **Nexys A7-100T** (Artix-7, 100 MHz). An **HC-SR04** ultrasonic sensor measures where the ball is, a ten-stage filter chain cleans up the measurement, a pipelined **PID** controller computes a correction, and a hobby **servo** tilts the beam to hold the ball at **12.80 in** from the sensor. There is no microcontroller and no soft processor: sensing, filtering, control and PWM all run as hardware logic.

```mermaid
flowchart LR
    S[HC-SR04<br/>echo] --> R[us_ranger<br/>F1 F2]
    R --> C[dist_calib<br/>F3]
    C --> F[meas_filter<br/>F4–F7]
    F --> P[BallBeamPID<br/>F8–F10]
    P --> W[Servo PWM<br/>20 ms frame]
    W --> B((Beam + ball))
    B -. sound .-> S
    F --> D[SSEG<br/>7-seg display]
```

## Team

| Member |
|---|
| Carlos Gonzalez |
| Jalen Lyles |
| Malachi Love |
| Ezekiel Oyebode |
| Alejandro Lopez |

> _TODO: add each member's role / contribution._

## Repository layout

| Path | Contents |
|---|---|
| [`src/BBa.v`](src/BBa.v) | **Final design** (top module `BBa` + 5 submodules). Submitted as `Group_8_Final_Code.v`. |
| [`constraints/Nexys-A7-100T.xdc`](constraints/Nexys-A7-100T.xdc) | Pin and clock constraints for the Nexys A7-100T |
| [`docs/`](docs/) | Project documentation (start with the index below) |
| [`docs/references/`](docs/references/) | Quick-reference PDF and the presentation slides |
| [`history/`](history/) | Earlier code drafts, kept to show how the design evolved |
| [`study/`](study/) | Study worksheet and answer key |

## Documentation

1. [Hardware and wiring](docs/hardware.md): parts list, pin map, how the rig is wired
2. [System architecture](docs/architecture.md): module hierarchy, signal path, fixed-point units, filters F1–F10
3. [Control theory and PID design](docs/control-theory.md): plant physics, control law, gains, safeguards
4. [Operating and tuning guide](docs/operation-and-tuning.md): switches, display, calibration, tuning procedure
5. [Development log](docs/development-log.md): how the code evolved and what we debugged along the way
6. [Testing and results](docs/testing.md): verification done, hardware test plan and measured results

## Getting the code

Clone the repository with Git (Linux, macOS, or Git Bash on Windows):

```bash
# 1. Go to the folder where you want the project
cd ~/projects            # any folder you like

# 2. Clone the repository
git clone https://github.com/gpc118/BallBeam-FPGA.git

# 3. Enter the project folder
cd BallBeam-FPGA

# 4. Later, pull the team's latest changes
git pull
```

To send your own changes back (collaborators only):

```bash
git add -A
git commit -m "Describe your change"
git push
```

## Quick start

1. Create a Vivado project for part **xc7a100tcsg324-1** (Nexys A7-100T).
2. Add `src/BBa.v` as a design source and `constraints/Nexys-A7-100T.xdc` as a constraint.
3. Set `BBa` as the top module, then run Synthesis, Implementation and Generate Bitstream.
4. Wire the servo to **JA1**, the sensor Trig/Echo to **JB2/JB1** (see [hardware.md](docs/hardware.md)), and program the board.
5. Start in manual mode (`sw[15] = 0`), level the beam, then flip `sw[15]` to 1 for automatic control.

## Key numbers

| Parameter | Value |
|---|---|
| Set point | 12.80 in from the sensor |
| Sample period | 60 ms (16.7 Hz) |
| Clock | 100 MHz (10 ns) |
| Gains KP / KI / KD | 25 / 1 / 250 (internal units) |
| Servo pulse range | 1.2–1.8 ms, centered at 1.5 ms |
| Usable beam travel | 0–22 in |

