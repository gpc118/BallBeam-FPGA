# Operating and Tuning Guide

## Switches

| Switch | Function |
|---|---|
| `sw[15]` | **0 = manual**, **1 = automatic (PID)** |
| `sw[14:0]` | Manual servo pulse: 0 → 1.0 ms, all ones → ~2.0 ms |
| `sw[0]` | **1 = show servo pulse in µs** on the right half of the display (calibration aid). Also the manual pulse LSB, which only moves the pulse by ~30 ns. |

## 7-segment display

Digits are numbered 7 (leftmost) to 0 (rightmost).

| Digits | Normal (`sw[0] = 0`) | Calibration (`sw[0] = 1`) |
|---|---|---|
| 7–5 | Filtered distance `xx.x` in | same |
| 4–1 | Error `-xx.x` in (set point − distance) | Servo pulse `xxxx` µs |
| 0 | Mode: **A** = auto, **d** = manual, **E** = sensor fault | same |

Other indicators:

- **LED16 red** (`red1`): on while the ball is short of the target (error > 0).
- **JA2** (`TestA2`): the cleaned-up echo signal, for checking the sensor on an oscilloscope.

## Calibration procedure

1. **Level the beam.** In manual mode with `sw[0] = 1`, adjust `sw[14:1]` until the ball rests without rolling. Read the pulse in µs from the display, then set
   `LEVEL_TRIM = (µs − 1500) × 100`
   and rebuild.
2. **Check direction.** Switch to auto with the ball at the far end. The beam must tilt to roll the ball toward the sensor. If not, set `SERVO_DIR = -1`.
3. **Check distance.** Place the ball at known distances and compare with the display. The two-point calibration in `dist_calib` maps raw 0.80–19.60 in to 0–22.00 in; adjust `RAW_OFFS` and `CAL_GAIN` if the rig changes.

## Tuning procedure

Change one thing at a time so it is clear what each gain does.

1. **Raise KP** with `KI = 0` until the ball returns toward the set point and slightly overshoots.
2. **Raise KD** in steps of 25–50 until the overshoot is gone. If the servo chatters, back off one step.
3. **Add KI** one step at a time until the steady-state offset disappears.

> _TODO: record the gains we tried and the final values that worked on our rig._

| Trial | KP | KI | KD | Observation |
|---|---|---|---|---|
| 1 | 10 | 0 | 10 | Ball sat at the far end; push too weak |
| 2 | 40 | 2 | 60 | Ball moved but swung between two points |
| 3 | 25 | 1 | 250 | Final default (D raised for damping) |
| … | | | | _TODO_ |

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Display shows **E** | No valid echo for 8 samples | Check sensor wiring, Echo level shifting, and that the ball is in the sensor's view |
| Ball runs away from the set point | Servo direction reversed | Flip `SERVO_DIR` |
| Ball oscillates between two points | Not enough damping | Increase `KD` |
| Ball stops short of the target | Friction / stiction, no integral | Increase `KI` |
| Servo buzzes at rest | Too much `KD` or noise | Lower `KD` one step or widen `DEADBAND` |
| Beam jumps when switching to auto | Integral or pulse not tracking | Should not happen with bumpless transfer; check `sw[15]` is clean |
