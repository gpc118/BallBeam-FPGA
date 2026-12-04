# System Architecture

The whole controller is one synchronous design clocked at 100 MHz. A new measurement starts every 60 ms, and each block passes a one-clock **valid** pulse to the next so no stage ever reads a result before it is finished.

## Module hierarchy

```mermaid
flowchart TB
    TOP["BBa (top)<br/>clk100, sw, seg, disp, PWM, Trig, Echo, red1, TestA2"]
    TOP --> US1["us_ranger · US1<br/>Fires the HC-SR04, times the echo (F1, F2)"]
    TOP --> CAL1["dist_calib · CAL1<br/>Ticks → calibrated 0.01 in, no dividers (F3)"]
    TOP --> FLT1["meas_filter · FLT1<br/>Median, jump gate, α–β tracker, coast/fault (F4–F7)"]
    TOP --> PID1["BallBeamPID · PID1<br/>6-stage pipelined PID (F8–F10)"]
    TOP --> SSEG["SSEG · IN106<br/>Double-dabble BCD, drives the 8 digits"]
    TOP --> PWM["Logic inside BBa<br/>Manual pulse, frame-latched servo PWM, status"]
```

| Module | File section | Purpose |
|---|---|---|
| `BBa` | [src/BBa.v:14](../src/BBa.v) | Top level: mode select, manual pulse, servo PWM, status and display values |
| `us_ranger` | [src/BBa.v:162](../src/BBa.v) | 60 ms trigger timer, echo synchronizer and vote, echo width counter |
| `dist_calib` | [src/BBa.v:232](../src/BBa.v) | Converts echo ticks to calibrated distance with constant multiplies |
| `meas_filter` | [src/BBa.v:268](../src/BBa.v) | Rejects bad readings and estimates position and velocity |
| `BallBeamPID` | [src/BBa.v:363](../src/BBa.v) | PID control law with deadband, integral zone, clamps and slew limit |
| `SSEG` | [src/BBa.v:463](../src/BBa.v) | Binary-to-BCD and 8-digit multiplexed display |

## Number formats

Everything is integer or fixed-point; there are no floating-point or divider circuits.

| Name | Meaning | Example |
|---|---|---|
| c-in | distance in 0.01 in | `1280` = 12.80 in |
| Q4 | value × 16 (4 fractional bits) | position `20480` = 1280 c-in |
| pulse | servo pulse width in 10 ns clocks | `150000` = 1.5 ms |
| ticks | echo width in 10 ns clocks | `189630` ≈ 12.8 in raw |

## Signal path: the ten conditioning stages

Stages are listed in the order a measurement passes through them.

| Stage | Module | Name | What it does |
|---|---|---|---|
| F1 | `us_ranger` | Echo vote | The echo is synchronized through a 3-flop chain and changes state only when 3 samples in a row agree, so glitches under ~30 ns are ignored. |
| F2 | `us_ranger` | Width gate | Rejects echoes shorter than 4000 ticks (~0.27 in). Times out after 3 ms waiting for the echo to rise, or 4.5 ms of echo (~30 in). |
| F3 | `dist_calib` | Two-point calibration | raw = ticks × 27/4000; cal = (raw − 0.80 in) × 220/188, clamped to 0–22 in. Both ratios are precomputed constants multiplied and shifted (×2³² and ×2¹⁶), over 3 pipeline stages. |
| F4 | `meas_filter` | Median of 3 | Middle of the last three readings, so a single spike is never used. |
| F5 | `meas_filter` | Jump gate | A reading more than 4 in from the prediction is rejected. After 3 rejects in a row the filter re-acquires on the new value. |
| F6 | `meas_filter` | α–β tracker | Predict `xp = x + v`, residual `r = z − xp`, correct `x = xp + r/2`, `v = v + r/8`. Shifts only. |
| F7 | `meas_filter` | Coast and fault | On a missed echo, predicts forward and decays velocity by 1/4. After 8 misses in a row (0.48 s) it raises `fault`. |
| F8 | `BallBeamPID` | Soft deadband | Error within ±0.10 in counts as zero; outside, the band is subtracted so the output has no step at the edge. |
| F9 | `BallBeamPID` | Conditional integral | Integrates only within 3.00 in of the target and when the output is not saturated. Clamped to ±I_LIMIT. |
| F10 | `BallBeamPID` | Slew limit and safe states | Output moves at most 40 000 clocks (0.4 ms) per update. Fault sends the beam to level. Manual-to-auto is bumpless. |

## Timing design choices

| Area | Original drafts | Final design |
|---|---|---|
| Distance math | 64-bit dividers | Constant multiply + shift, 3 stages |
| Data handoff | PID read distance 10 ns after the echo count changed | Valid pulse delayed to match the math |
| PID math | All in one clock | 6-stage pipeline (60 ns latency) |
| Servo PWM | Pulse could change mid-frame | Latched once per 20 ms frame, registered output |
| Display | ÷10, ÷100, mod 10 | Reciprocal multiply + sequential double dabble |
| Sample period | 60 ms after each echo | Fixed 60 ms free-running timer |

A measurement arrives only every 60 ms, so spreading math over a few extra clocks costs nothing in response time and lets every path fit the 10 ns budget.

## Servo PWM

A 21-bit counter runs from 0 to 1 999 999 (20 ms). At the end of each frame the current PID output is latched into `PulseLatched`, and `PWM` is high while the counter is below it. The PID output is clamped to 120 000–180 000 clocks (1.2–1.8 ms).

In manual mode the pulse comes from the switches:

```
ManualServoPulse = 100000 + (sw[14:0] × 3125) >> 10      // 1.0 ms … ~2.0 ms
```
