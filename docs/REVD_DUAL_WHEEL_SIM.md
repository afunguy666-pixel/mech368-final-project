# RevD dual-wheel straight, turn and encoder-loss runs: simulation vs car

Data: the 2026-12-02 hand-off, unchanged in `sim/data/revd-20261202/`.
Firmware: the sketch on the Nano after straight-line tuning, unchanged in
`firmware/revd/RevD_DualWheelBench/`, run as-is in fwsim.
The Chinese write-up ([REVD_DUAL_WHEEL_SIM.zh-CN.md](REVD_DUAL_WHEEL_SIM.zh-CN.md)) has the full discussion.

## Results

| Metric | Car | Simulation, 10 seeds: median [range] |
|---|---|---|
| `ramp 3 3 4000`, yaw 0.5 s after drive start | +6.81° | +6.47° [+6.44, +6.48] |
| `ramp 3 3 4000`, drive end / after coast | +10.56° / +11.53° | +8.69° / +9.20° |
| `straight 3 3 4000`, yaw at 0.5 s | +1.51° | +1.26° [+1.26, +1.30] |
| `straight 3 3 4000`, max abs yaw | 2.08° (while coasting) | 1.36° (at launch) |
| `straight 3 3 4000`, after coast | +1.48° | +0.51° [+0.40, +0.63] |
| `turn 90 3 2` error | +0.40°, −0.67°, −0.20° | −0.39° [−0.43, −0.37] |
| `turn -90 3 2` error | +0.63°, −0.07°, +0.24° | +0.53° [+0.46, +0.57] |
| Left encoder lost: stop | `encoder-stalled-or-reversed`, 0.68 s | same, 0.68 s (10/10) |
| Left encoder lost: yaw at stop | +6.76° | −5.85° (encoder only), +7.13° (encoder and left motor) |

## Model

- The DRV8833 is driven IN1 = PWM, IN2 = direction. With IN2 LOW the PWM
  off-state coasts (fast decay); with IN2 HIGH it brakes (slow decay). Because
  `MOTOR_R_INVERT = 1`, forward is fast decay on the left wheel and slow decay
  on the right. At 3 rad/s the left wheel needs 0.52 duty in the air and
  0.65–0.69 on the floor, the right wheel 0.20. On the floor the left wheel
  starts about 0.35 s after the right wheel, which is the launch yaw.
- `sim/fwsim/MotorPlant.h`: slow decay I = u − x; fast decay
  I = β·max(0, |u| − u0)^n·(1 − x)/(1 + x); dω/dt = (ω0/τ)·I − friction − floor load.
- Fit and hold-out split (`scripts/revd-motor-fit.py`):
  - motors from four bench logs (open-loop replay of the logged duty);
  - floor load (roll 3.2, scrub 5.3 rad/s²) and effective track width
    (147.5 mm with the 32.5 mm CAD wheel radius) from mounted-straight-a,
    mounted-left90-a and mounted-right90-a;
  - every other run is used only for validation.
- Bench hold-out at gains 20–25/150: overshoot and settling within 0.1 s of
  the car. At Kp = 50 the car overshoots 30% and the model 4%, so the model
  lacks some phase lag.

## Findings

- The launch mechanism and its correction are reproduced. The remaining
  ramp-baseline gap is about half the 0.5–1.0 s transient and half a
  disturbance at 3.5 s where both wheels drop speed. That disturbance is not
  modelled; it may be the floor-tile seam, which is not confirmed.
- In straight-heading-4s the gyro yaw rate matches the right wheel driving
  alone, so the left wheel gave little or no drive. Losing the left encoder
  and the left motor together (an open J3 lead) reproduces the car. Check the
  J3 connector.
- If the encoder is lost 2 s into the drive (not tried on the car), the stop
  comes 0.58 s later, after a 14.5° swerve to the right.
- The handout thresholds for heading or turn error are not recorded in the
  repository, so the results are compared with the car's own runs only. Only
  one complete run of the final straight controller exists: its
  repeatability is not established.

## Reproduce

```bash
python3 scripts/revd-motor-fit.py
python3 scripts/revd-sim-compare.py --run --seeds 10 --plots docs/img/revd-sim
```
