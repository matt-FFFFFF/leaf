---
title: Vario IMU Gravity Performance Backlog
description: Findings and future tuning notes for IMU gravity estimation and stationary climb-rate errors.
---

# Vario IMU Gravity Performance Backlog

**Historical findings; status clarified 2026-10-21.** The clamp/gate changes proposed below
were implemented in `96df01d4` on July 15. That ICM learner accepted total acceleration
within **0.935–1.065 g** and vertical residual within **+/-0.10 g**, with learned gravity
clamped to **0.94–1.06 g**. It has since been replaced, as described in
[ICM estimator migration](#icm-estimator-migration). References below to a +/-2% clamp and +/-5% sample gate describe
the original failing configuration. The v3.2.8 bias-learning gate still uses the same two
sample tolerances.

The v3.2.8 replacement plan is recorded in the
[ST IMU and Separate Magnetometer Migration Backlog](st-imu-magnetometer-migration.md).
The implemented v3.2.8 path uses a gated Kalman acceleration-bias state and a saved flat
commissioning reference. The ICM path for v3.2.7 and earlier now uses the same filter, without
the commissioning reference. The findings below describe the original ICM issue.

## ICM estimator migration

ICM-20948 hardware (v3.2.7 and earlier) no longer learns the strength of gravity. It subtracts
nominal 1 g from the quaternion-projected vertical acceleration, and the Kalman filter learns the
remaining acceleration bias from the barometer, as on v3.2.8.

**Why:** the old learner skipped samples more than 0.065 g from 1 g. In rough air and turns most of
the skipped samples were above 1 g, so learned gravity was too low and climb read too high. In Leaf
recordings from v3.2.3 to v3.2.7, logged climb averaged 0.30 m/s above the change in pressure
altitude while circling, and 0.10 m/s above it in straight flight.

**Differences from v3.2.8:**

- Bias learning pauses only when total or vertical acceleration is more than **0.5 g** from
  normal, and for 2 seconds afterwards. With the v3.2.8 limits, simulated thermal flights allowed
  learning only about 2% of the time, so a sensor error that changed after takeoff was corrected
  slowly. The wider limits still pause learning during hard shaking.
- Learning also waits at startup while total acceleration is about 1 g but its vertical part is
  not, which means that the orientation has not settled.
- There is no flat commissioning reference. Learning starts from zero after each wake.

**Evidence so far is simulated.** Real flight tracks with added turbulence, sensor error and
orientation error were replayed through both estimators. Still to do on real ICM hardware:

- [ ] Compare on several units, including ones that read high or low at rest, across temperature
      and in different resting orientations.
- [ ] Record circling flights and repeat the comparison with pressure altitude.
- [ ] Decide whether the flat commissioning reference is worth adding for the ICM.

## Context

Some test units report a persistent non-zero climb rate while sitting stationary. A diagnostic
`vario.csv` log was captured from one affected unit after adding IMU/baro/gravity/Kalman diagnostic
fields. The main test session included:

- Leaf flat on a table, reporting about `0.1` to `0.3 m/s` climb.
- Leaf pitched upright about 90 degrees, reporting reduced climb closer to `0.0` to `0.2 m/s`.
- Leaf returned flat on the table, with the higher stationary climb returning.

This suggests the accelerometer scale error is not equal across orthogonal axes.

## Historical findings (before the July clamp/gate fix)

In the affected unit's flat orientation:

- Device/world vertical acceleration was around `1.048g` to `1.052g`.
- The gravity estimate was pinned at the then-current upper clamp of `1.020g`.
- The remaining vertical acceleration residual was about `+0.03g`.
- The Kalman/filter chain converted that residual into a persistent positive climb rate, commonly
  around `+0.18 m/s`.

In the upright orientation:

- The axis aligned with gravity was closer to nominal, around `1.00g` to `1.02g`.
- The gravity estimate was no longer stuck at the `1.020g` upper bound.
- The vertical acceleration residual was much closer to zero.
- The filtered climb rate dropped substantially.

The barometer did not appear to be the primary cause in this log. Baro altitude drift was much
smaller than the reported climb-rate bias, while the IMU vertical acceleration residual closely
matched the sign and persistence of the climb-rate error.

## Historical cause

The original gravity estimate clamp was too narrow for at least some IMU modules. A stationary IMU
whose aligned accelerometer axis reads above `1.02g` cannot be learned correctly because the
estimate is clamped before it reaches the observed resting value. The Kalman filter then sees a
small constant upward acceleration even when Leaf is motionless.

There was also a related gate: `GRAVITY_UPDATE_ACCEL_TOLERANCE_G` was `0.05g`. If we expect
some stationary IMUs to read as much as 6% high or low, then stillness detection must accept at
least that same error range. Otherwise, the samples needed to learn the corrected gravity value can
be rejected before they update the estimate.

## Historical changes (implemented in July 2026)

- Expand the gravity estimate clamp from `[0.98g, 1.02g]` to `[0.94g, 1.06g]`.
- Increase `GRAVITY_UPDATE_ACCEL_TOLERANCE_G` from `0.05g` to at least `0.06g`.
- Consider using `0.065g` for the accel tolerance to avoid rejecting otherwise-stationary samples
  at the edge due to noise and quantization.
- Remaining qualification: collect `vario.csv` logs from additional ICM units to assess the
  implemented bounds against observed variation and real motion.
- Repeat stationary flat/upright tests on those units and confirm:
  - `gravity_g` converges near the observed resting `awz_g`.
  - `vertical_accel_g` is near zero when stationary.
  - `climb_filtered_cms` settles near zero in multiple orientations.
  - Real movement still produces responsive climb/sink values.

## Open Questions

- How wide is the actual accelerometer scale-error distribution across a larger sample of Leaf
  units?
- Are high/low errors axis-specific enough that per-axis calibration should eventually replace a
  single gravity magnitude estimate?
- Should the diagnostic self-test record resting `accel_total_g`, axis values, and gravity estimate
  so manufacturing can identify outlier IMUs earlier?
