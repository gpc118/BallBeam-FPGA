# Control Theory and PID Design

## The plant

A ball on a tilted beam is **open-loop unstable**: any tilt makes the ball accelerate until it hits an end, so holding it still needs constant feedback.

For a ball rolling without slipping, the acceleration along the beam is

```
ẍ ≈ k · g · θ        k = 3/5 (hollow ball), 5/7 (solid ball)
```

The mass does not appear, so a 7 g ball rolls the same as a heavy ball of the same shape. Beam tilt sets **acceleration**, not position, which makes the beam a **double integrator** from tilt to position.

What that means in practice, from our numbers:

| Quantity | Value |
|---|---|
| Distance moved in one 60 ms sample at 12 in/s | ~0.7 in |
| Distance needed to stop at 12 in/s with a 3° counter-tilt | ~5.7 in |

Proportional control alone trades position for speed, so the ball swings between two points. We saw exactly that on the bench (see the [development log](development-log.md)). **Damping has to come from velocity.**

## Control law

```
u = KP·e + KI·∫e − KD·v
servo_pulse = 1.5 ms + SERVO_DIR · (u >> GSH)
```

- `e` = set point − filtered position (after the soft deadband)
- `v` = velocity from the α–β tracker (F6). Because d(e)/dt = −v when the set point is fixed, this is the derivative term **on the measurement**: it avoids noise from differencing quantized errors and avoids a kick when the set point changes.
- `GSH = 4` divides the sum by 16 to undo the Q4 scaling.

## Parameters

Defaults in [`src/BBa.v`](../src/BBa.v) (`BallBeamPID` instance at line 81):

| Parameter | Value | Meaning |
|---|---|---|
| `KP` | 25 | 25 µs of servo pulse per inch of error |
| `KI` | 1 | Integral time Ti ≈ 1.5 s |
| `KD` | 250 | Derivative time Td ≈ 0.6 s |
| `SERVO_DIR` | +1 | Set to −1 if the beam tilts the wrong way |
| `LEVEL_TRIM` | 0 | Pulse offset (10 ns clocks) that makes the beam level at "center" |
| `DEADBAND` | 10 | ±0.10 in |
| `I_ZONE` | 300 | Integrate only within 3.00 in of the set point |
| `I_LIMIT` | 160 000 | Caps the I term at 10 000 clocks (0.1 ms) |
| `SLEW` | 40 000 | Max change 0.4 ms per update |
| Pulse clamp | 120 000–180 000 | 1.2–1.8 ms |
| `SETPOINT_C` | 1280 | 12.80 in |

These gains are a starting point for bench tuning; see the [tuning procedure](operation-and-tuning.md#tuning-procedure).

## Pipeline

The PID runs as a 6-stage pipeline, triggered by the filter's `upd` pulse:

| Stage | Work |
|---|---|
| S1 | Capture error (after deadband) and velocity |
| S2 | P = KP·e, D = KD·v, clamp next integral, check integral zone |
| S3 | I = KI·integral |
| S4 | Sum and shift: corr = (P + I − D) >> 4 |
| S5 | Add to center, clamp to 1.2–1.8 ms, force center on fault, flag saturation |
| S6 | Update integral (only if in zone and not saturated), slew-limit the output |

## Safeguards

| Safeguard | Why |
|---|---|
| Soft deadband | Stops the servo hunting when the ball is already at the target |
| Conditional integral + clamp | Prevents integral windup while the ball is far away or the servo is saturated |
| Slew limit | One bad value cannot slam the beam |
| Fault → level | If the sensor loses the ball for 0.48 s, the beam returns to level and the display shows **E** |
| Bumpless transfer | In manual mode the PID output tracks the manual pulse and the integral is cleared, so switching to auto starts from the current beam angle |
