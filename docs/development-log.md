# Development Log

How the design got from the instructor's starter code to the final controller. All the drafts are kept in [`history/`](../history/).

## Timeline

| Stage | File | What changed |
|---|---|---|
| Starter code | [`history/baseline/Instructor_Starter_Code.docx`](../history/baseline/) | Instructor-provided `BBa`: servo set from switches with min/max limits, ping sensor result shown in hex. No controller. |
| Servo test | [`history/team/01_servo_pwm_test.v`](../history/team/01_servo_pwm_test.v) | Standalone PWM test: switches mapped to a 1–2 ms pulse. |
| Sensor + display | [`history/team/02_bb_source_code.v`](../history/team/02_bb_source_code.v) | Ultrasonic state machine (60 ms cycle, 10 µs trigger), distance in tenths of an inch, two-point calibration, manual/auto switch with PID still to come. |
| First PID | [`history/team/03_bb_automatic_mode.v`](../history/team/03_bb_automatic_mode.v) | `BallBeamPID` added (KP = 100, KI = 0, KD = 100), `DistanceValid` pulse to trigger the PID. |
| Smoothing | [`history/team/04_new_new_code.v`](../history/team/04_new_new_code.v) | Added a smoothed distance before the PID. |
| Alejandro's versions | [`history/team/05_alejandro_code.v`](../history/team/05_alejandro_code.v), [`06_...`](../history/team/06_alejandro_new_code.v) | Distance filtering and gain experiments (KP 250 → 100, KD 100). |
| Optimized rewrite | [`history/carlos/01_BBa_optimized.v`](../history/carlos/01_BBa_optimized.v) | New pipeline `us_ranger → dist_calib → meas_filter → BallBeamPID`; 0.01 in units, Q4 fixed point, no dividers. |
| Retune | [`history/carlos/02_BBa_optimized_retuned.v`](../history/carlos/02_BBa_optimized_retuned.v) | Gains 10/0/10 → 40/2/60 (too weak, no I to beat stiction). |
| Patrol experiment | [`history/carlos/03_BBa_patrol.v`](../history/carlos/03_BBa_patrol.v) | Added `sp_patrol`: `sw[14]` moves the set point back and forth between two points. Not kept in the final. |
| **Final** | [`src/BBa.v`](../src/BBa.v) | "Blended" design: the original `BBa` structure plus filters F1–F10, pipelined PID, D on velocity, frame-latched PWM. |

> _TODO: fill in who wrote each draft and the dates if they matter for grading._

## Debugging: why the ball stuck at 22.0 in

On the bench we went through three failure modes in order:

1. **Ball sat at the far end.** The gains were too weak and there was no integral, so the correction never grew big enough to move it.
2. **Ball swung between two points.** More gain moved it, but the beam is a double integrator and there was no effective damping, so P-only control just oscillated.
3. **Display froze at 22.0 in.** We traced this to three hidden defects:

| Defect | What happened | Fix |
|---|---|---|
| Silent timeout | The 3 ms echo timeout equals 20.25 in raw. Far readings were thrown away, so the PID stopped updating and the servo held its last pulse. | Timeout raised to 4.5 ms (~30 in) and a miss path added so the filter keeps running (F2, F7) |
| Read too early | The PID sampled the distance 10 ns after the echo count changed, before the 64-bit dividers had settled. | Divider-free calibration pipeline with a matched valid pulse (F3) |
| Too little push | 9.2 in of error gave only 0.09 ms of correction, with no integral to grow it. | Retuned gains and added a conditional integral (F9) |

## Lessons learned

- **Clean the data first.** A noisy, sometimes-missing echo has to become a trustworthy position and velocity before the controller can use it.
- **Damp with velocity.** The plant is a double integrator; D on estimated velocity is what stops the two-point oscillation.
- **Respect the clock.** No dividers, pipelined math and valid pulses keep every path inside 10 ns.

## Future work

- Faster sensor (optical time-of-flight) to beat the 60 ms ultrasonic cycle
- Temperature compensation for the speed of sound
- Full Kalman filter to cut velocity lag
- Measure the beam angle for an inner control loop
