# Structural robustness development protocol

This protocol fixes the levels, seeds and cases before running the robustness comparison. The original V1 simulator remains the reference at all-zero mismatch. The tested controllers are corrected V1 and StageAGuarded. Both use standard allocation in A and adaptive allocation in E, as defined in the original benchmark. All online parameters stay fixed across levels. The StageAGuarded nominal-wrench ablation only disables observer-derived wrench feedback to the EKF and is scored separately.

## Perturbation levels

| Family | Mild | Moderate | Strong |
|---|---|---|---|
| Hydrodynamics | +0.12 scale on quadratic drag, 12 kg/m coupling | +0.28 scale, 28 kg/m coupling | +0.50 scale, 52 kg/m coupling |
| Actuator | +20 ms lag scale, 2 N dead zone, exponent 1.07 | +40 ms, 4 N, 1.15 | +65 ms, 7 N, 1.27 |
| Current | 0.06 m/s north sine amplitude | 0.13 m/s | 0.23 m/s |
| Sensors | DVL/depth/USBL delays 20/20/100 ms, DVL/USBL loss 1/3% | 60/40/300 ms, 4/8% | 120/80/600 ms, 10/20% |

The hydrodynamic diagonal multipliers are 1 plus the level scale times [1, 0.7, 1.1, 0.65, 0.8, 0.9]. A quadratic cross-axis drag term is constructed from four directional projections of relative flow. The projection scales body angular rates by a 0.40 m length to put them in speed units. Its coefficients are nonnegative.

Nominal actuator lag is 75 ms. The additional lag is multiplied across channels by [0.8, 1.2, 1.05, 0.9, 1, 0.85, 1.1, 0.95]. Dead-zone width applies to signed equivalent-thrust requests, and the exponent shapes the force after dead-zone removal while preserving asymmetric endpoints. Existing shaft slew limits and injected loss remain active.

The east and down current amplitudes are 0.75 and 0.30 times the north amplitude. Periods are 32, 43 and 57 s, with phases 0.35, 1.1 and −0.6 rad. The same spatially uniform field and its time derivative enter the relative-flow plant only.

The transport queue samples aids on the existing measurement ticks and delivers them after a fixed delay per stream. Additional loss is a separate seeded Bernoulli draw per acquisition. Depth and IMU have no additional loss. The IMU remains synchronous so the prescribed 100 Hz observer clock is intact. The EKF processes arrived aids at its current update, as its existing model has no delayed-state correction. The original USBL outage acts on measurement acquisition.

These values are illustrative stress levels for a compact simulated inspection vehicle. No coefficient is derived from vehicle measurements.

## Cases and scoring

- Use six distinct development seeds, 8501–8506. Use the same sensor noise, initial perturbation, imposed fault, and additional sensor-loss stream for paired systems.
- Run A healthy and E with 70% T2 loss at 15 s and USBL blackout during acquisition from 22 to 27 s. Include the matched reference, each of four families at all three levels, and only two combined profiles. All families are moderate or all are strong in the combined profiles.
- Run the nominal-wrench StageAGuarded ablation in faulted E only for matched, actuator moderate, actuator strong, and combined strong. These 24 runs are separate from the 360 comparison runs.
- Retain failures and score tracking, estimation, innovation/prediction consistency, detection, effort and command limits. Report absolute means, worst runs, and degradation relative to the same version's matched case. Report 0.20 m post-fault RMSE as a descriptive mission tracking flag, not a stability threshold. Numerical stability uses the existing finite-state, 10 m deviation and 1.2 rad Euler-angle guard.
- Detection counts refer to the first irreversible latch. Separate pre-onset false alarm, wrong isolation after onset, missed detection with no latch, and successful isolation. Assess mechanism by looking at the recorded wrench prediction error, observer scores, saturation, sensor delivery counts and estimation consistency on representative failures.
- Reserved seeds 9201–9230 are excluded. No holdout entry point is part of these commands. No per-level tuning is permitted.
