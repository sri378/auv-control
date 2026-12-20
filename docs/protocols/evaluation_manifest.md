# Holdout evaluation protocol

The protocol was established before the holdout evaluation. The selected system uses the IMU-driven 15-state ESKF, acquisition-time replay, bounded integral control with anti-windup, constrained nominal-health allocation, zero operational probe and individual diagnosis without control feedback. The disturbance observer remains an archived alternative. No new algorithm, tuning, severity selection or replacement-seed search is part of this evaluation.




## Amendment to the original 360-case plan

The original plan is preserved in HOLDOUT_READINESS.md (research archive) and the historical `final_jobs` definition in [run_performance.m](../../experiments/performance/run_performance.m). It assigned 30 reserved seeds to five primary conditions and one round-robin stress condition, comparing V0 and V6: 300 primary plus 60 stress records. The four extra stress families received 8, 8, 7 and 7 seeds. Its adaptive allocation, identification probe, dynamics-driven estimation and V6 candidate precede the selected architecture.

This amendment replaces that future execution assignment with a balanced comparison of the final architecture and controlled alternatives. The original evidence and definitions remain unchanged. [original_360_reference.csv](../../manifests/evaluation/original_360_reference.csv) reproduces the original 360 assignments as `SUPERSEDED_REFERENCE_ONLY`; none is an additional scheduled run. Historical early/later/different-thruster stress cases are not claimed to be covered by the new factorial.

The amended design schedules **1,200 actual simulations and output records: 30 reserved seeds × eight physical profiles × five arms**. It contains 240 seed/profile blocks, 32 planned profile-level contrasts and 960 matched seed/contrast pairs. There are **30 distinct random draws**, not 240 independent draws. Repeating a seed across arms and profiles creates matched contrasts and dependent records. This is 840 more scheduled executions than the superseded 360-case design; the old 360 are not additional runs. No additional stochastic simulation seeds are assigned. Seeds 9201–9230 are assigned only after explicit authorization to document the reserved design; execution is separately prohibited. Earlier configuration reads incidentally exposed legacy reserved-seed declarations. No reserved draw was executed and no holdout outcome was used in architecture selection or this design. No reserved result is read by the preparation tools.

The original V0/V6 comparison is replaced by a genuinely preserved StageAGuarded historical policy and four controlled configurations. All eight profiles use the physical definitions used in the controller comparison. This removes the earlier programmed USBL blackout from the fault-only condition so it can identify the response to actuator loss; delayed/lost aiding is measured in Transport and Combined. It also replaces four unevenly assigned historical stresses with equally sampled hydrodynamic, actuator, environmental, transport and combined uncertainty. This is a deliberate scope change, not reproduction of the original 360 conditions.

## Compared configurations

All configurations share the physical scenario, trajectory, imposed fault, sensor calibration, baseline plant current and seed within a matched block. Truth remains inside plant/sensor generation and offline evaluation. No arm is supplied the realized actuator response, physical mismatch parameters or fault schedule as an online input.

| Arm | Navigation | Controller and allocation | Interpretation |
|---|---|---|---|
| `historical` | StageAGuarded / navigation comparison B 18-state dynamics-driven EKF, including health-aware prediction and uncertainty | Historical cascade, own 20 N probe tapering toward 4 N after latch; adaptive health allocation only in faulted profiles | Historical whole-system reference |
| `model` | Nominal-wrench dynamics-driven EKF (configuration C) with nominal-wrench prediction | Shared original cascade, nominal health, fixed zero probe | Controlled dynamics-driven reference |
| `arrival` | 15-state IMU ESKF (configuration D); arrival-time aiding | Same cascade, allocator objective and zero probe as model | Navigation package contrast |
| `replay` | IMU ESKF (configuration E); acquisition-time replay, .70 s history | Same cascade, allocator objective and zero probe | Replay contrast |
| `final` | Same replay ESKF | Selected bounded PI, nominal-health allocation and zero probe | Final architecture and controller contrast |

Historical fault-related policies are preserved, including the possibility of incorrect reconfiguration. Adaptive versus nominal historical allocation is a design-time scenario-policy distinction inherited from the baseline, not an online supply of the realized fault class or onset. The other arms keep the same fault detector but never use its label or estimated effectiveness for navigation or allocation. The bounded integral retains its two-second integral time, .25 s allocator-error back-calculation time and scaled wrench radius .6. No DOB correction is active in the final arm.

For every profile, preregister `arrival − model`, `replay − arrival`, `final − replay`, and `final − historical`. The first includes the IMU navigation adapter's use of bias-corrected measured angular rate in feedback; it estimates a navigation-package effect rather than a pure estimator equation effect. Replay versus arrival holds that adapter fixed. Final versus replay holds navigation and nominal allocation fixed and estimates the integral-controller effect. Final versus historical includes controller, estimator, probe and allocation changes and supports only a whole-system conclusion. Closed-loop states and measurement values can diverge through feedback despite matched random streams.

Healthy, FaultOnly, HealthyActuator, FaultActuator, Hydro and Current have no added transmission delay. Their 180 arrival-arm executions are retained as trajectory-science negative controls: the matched arrival/replay non-timing histories are expected to agree, and deviations must be investigated and reported. They still produce their own actual runtime, per-epoch latency, history-memory and failure observations. Neither their outputs nor their timing/footprint fields are aliases or copied from replay. The corresponding 180 expected-zero replay-minus-arrival pairs remain labeled negative controls within the 960 planned pairs; they add no independent draws or evidence of superiority. Transport and Combined supply the 60 delayed-aiding replay-minus-arrival pairs. Timing and memory conclusions always use each method's own observations.

## Physical profiles and parameters

Each simulation uses the existing 40 s inspection trajectory and 200 Hz integration, 100 Hz IMU/navigation, 50 Hz control, 20 Hz DVL, 10 Hz depth and 2 Hz USBL clocks. Baseline plant current equals the controller model current, `[.14; −.07; .02]` m/s. No profile adds a programmed aiding blackout. Regular aid transmissions and the specified loss process remain active. Initial perturbations, sensor noise and independent extra-loss stream are generated from the same seed in each arm. The extra-loss stream uses the existing seed offset 1198237.

| Profile | Fault | Levels [hydro, actuator, current, sensors] | Primary engineering question | Secondary reporting |
|---|---|---|---|---|
| Healthy | None | [0,0,0,0] | Matched tracking, effort and command-rate criteria | Navigation, attitude, healthy alarms, timing |
| FaultOnly | T2 loss | [0,0,0,0] | Matched degraded-actuator performance and acceptance criteria | Controller effect, first isolation and delay |
| HealthyActuator | None | [0,3,0,0] | Healthy actuator uncertainty | Healthy alarms, navigation, effort, saturation |
| FaultActuator | T2 loss | [0,3,0,0] | Actuator loss under actuator-model uncertainty | PI effect, pre-onset/wrong isolation, effort |
| Hydro | None | [3,0,0,0] | Hydrodynamic uncertainty and navigation | Common-coordinate consistency, healthy alarms |
| Current | None | [0,0,3,0] | Environmental disturbance and integral control | Navigation, effort, saturation, healthy alarms |
| Transport | None | [0,0,0,3] | Delayed/lost aiding and replay | NIS, physical packet counts, latency, history |
| Combined | T2 loss | [3,3,3,3] | Joint structural uncertainty with actuator loss | Controller effects, detector failures, worst cases |

Every injected fault is the existing 70% T2 effectiveness loss beginning at the 15 s integration tick. No other thruster, loss severity or onset is inferred to be covered. HealthyActuator is required alongside FaultActuator to distinguish a generic model-mismatch effect from a fault-specific response.

The exact parameter generator is `mismatch_spec`; its level-three values are frozen without retuning:

- Hydrodynamics multiplies the quadratic diagonal by `[1.50;1.35;1.55;1.325;1.40;1.45]`, adds the existing nonnegative directional quadratic drag with coupling coefficient 52, and uses the .40 m angular scaling. The existing projection directions stay fixed.
- Actuator uncertainty adds `[.052;.078;.06825;.0585;.065;.05525;.0715;.06175]` s to the nominal .075 s lag; the common dead zone is 7 N and the endpoint-preserving exponent is 1.27. Existing asymmetric thrust endpoints, shaft slew limits and imposed effectiveness loss remain active.
- Environmental current has north/east/down amplitudes `[.23;.1725;.069]` m/s, periods `[32;43;57]` s and phases `[.35;1.1;−.6]` rad. The relative-flow plant alone receives this perturbation and its derivative.
- Transport adds DVL/depth/USBL delays `[.120;.080;.600]` s and independent additional loss probabilities `[.10;0;.20]`. IMU remains synchronous; aids carry acquisition and arrival identities. Replay retains the fixed .70 s horizon, with no horizon adjustment from outcomes.

These are illustrative simulation stresses, not measured vehicle uncertainties. [scenarios.json](../../manifests/evaluation/scenarios.json) and [arms.json](../../manifests/evaluation/arms.json) are the machine-readable definitions. `evaluation_case(arm,profile)` implements these choices without adding algorithms.

## Record and pairing ledger

[jobs.csv](../../manifests/evaluation/jobs.csv) enumerates every simulation, with stable identifier `eval_v1_{Seed}_{Profile}_{arm}` and expected output `results/evaluation/runs/{ID}.csv`. Each ID must produce exactly one atomic final CSV row, including a row on failure. Pair groups are `{Seed}_{Profile}`; seed clusters are `{Seed}`. Arm order rotates deterministically within seed/profile blocks. Four declared shards contain 300 jobs each. Reordering or sharding must preserve the identifiers, seed assignments and all comparisons.

[expected_jobs.csv](../../manifests/evaluation/expected_jobs.csv) is the immutable expected-job ledger, initially marked `PLANNED_NOT_EXECUTED`. Execution status belongs in a separate actual-run ledger; it must not overwrite the pre-specified assignments. Before analysis, require exact equality of the expected and observed ID sets, no duplicate or unexpected rows, matching metadata and source/configuration hashes, and separate identification of failed, missing and partial outputs. The 360 reference assignments do not enter this reconciliation.

Both `jobs.csv` and `expected_jobs.csv` contain 1,200 entries for 1,200 actual executions. There are no derived output rows. The 32 profile-level contrasts each contain 30 matched pairs, with the same 30 seed clusters reused throughout; no aliasing or repeated-profile count increases the sample size.

## Metrics and statistical units

Primary metric families are position tracking RMSE on 15–40 s, navigation position error RMS, and distance of normalized NEES from one. The profile table fixes the associated primary engineering questions. Report every arm and every profile together, including negative and unsuccessful conditions. No pooled percentage across unrelated scenario families will substitute for those cells.

Tracking RMSE is the square root of the mean squared three-dimensional NED position error norm. Full-run tracking uses all existing plant ticks on 0–40 s; primary post-boundary tracking uses ticks at or after 15 s. On healthy profiles 15 s is a scoring boundary, not a fault onset. Report full-run wrapped-Euler attitude tracking error in degrees. Navigation position/velocity error and local rotation-log attitude error are scored at IMU epochs in common physical coordinates; estimation attitude RMS uses radians, with an explicitly labeled conversion to degrees if displayed. Do not silently substitute Euler tracking error for rotation-log estimation error.

Secondary metrics include full-run position tracking and estimation RMSE; attitude tracking and estimation; velocity error; 15–20 s transient and 25–40 s late tracking where available; produced and command squared-thrust effort in N²·s; RMS command variation at the 50 Hz command clock; actuator saturation fraction; normalized requested-minus-applied wrench error; and maximum position deviation. Squared thrust is an effort proxy and is not electrical energy. Retain all per-arm worst values and their seed/ID, including tied maxima and worst instability cases.

Full NEES is divided by the estimator's own state dimension, 18 for historical/model and 15 for arrival/replay/final. Report both its mean and `abs(NormalizedNEES−1)`; neither overconfidence nor underconfidence counts as improved consistency merely by reducing NEES. Report NED position, NED velocity and local-attitude marginal NEES using each 3×3 marginal covariance, and their distances from dimension-normalized one. Full-state scores have different underlying state spaces; common-coordinate marginals carry the controlled physical comparison.

DVL, depth and USBL NIS use dimensions 3, 1 and 3. The IMU is an input in the ESKF and has no comparable ESKF observation NIS. Count each physical aid ID once at first admission; replay's innovation is the one computed at the aid's acquisition epoch during reconstruction, while arrival mode uses its current-state innovation. Do not count reprocessed history as new measurements. Report packet counts, and keep the central two-sided 95% chi-square coverage (`NEES95`/`NIS95`) distinct from the one-sided 95% ellipsoid fraction (`*Ellipsoid95`). Temporal coverage is a descriptive per-run fraction, not a collection of independent Bernoulli trials.

Monitoring-only fault detection uses the first irreversible latch. Healthy alarms, false alarms before fault onset, correct post-onset T2 isolations, wrong post-onset isolations and no-latch misses are separate outcomes. On a completed faulted run, the latter four categories must sum to one. Correct delay is defined only when the first latch is correct and post-onset; it must remain missing otherwise. Compare delays only on seeds where both arms meet that condition, and publish the selected denominator. Neither successful-case delay nor exclusion of false alarms before fault onset is allowed to hide misisolations or misses. The −1 missing-latch sentinel must never enter a mean time.

## Paired inference and acceptance rules

For each profile, pair the same seed for the four declared contrasts. Use 50,000 bootstrap resamples of the entire vector of paired seed differences, sampled with replacement from the 30 planned draws. The PRNG is Python `random.Random` (MT19937), with a reproducible cell seed equal to the integer represented by the first 16 hexadecimal digits of SHA-256 of `evaluation-v1|{profile}|{contrast}|{metric}`. Sort bootstrap means and use zero-based indices 1249 and 48749 for the two-sided percentile 95% interval. Record the contributing seeds, planned/complete/finite denominator, mean, interval, median, extrema and worst IDs. Ratios use the arithmetic mean of within-seed candidate/reference ratios, not a ratio of group means; denominators must be positive and finite.

Event probabilities receive per-profile/per-arm Wilson 95% intervals; paired event changes use the same seed bootstrap. Degenerate bootstrap intervals from identical observed differences do not imply a known population rate. Do not resample individual time samples or repeated profiles as independent draws. Any additional descriptive average across profiles must first form a single per-seed statistic across all those profiles, then resample seed clusters. It has no new acceptance criterion.

Intervals for structural-stress and mechanism comparisons are exploratory and profile-specific, with no familywise superiority claim. The architecture is already selected; evaluation outcomes cannot select a new algorithm, modify thresholds or trigger tuning. The matched engineering decision is a conjunction of predeclared criteria, with every component reported:

- For final versus historical in each of Healthy and FaultOnly, the upper paired 95% tracking difference limit must be ≤+.03 m, and upper paired squared-produced-thrust and RMS-command-rate ratio limits must each be ≤1.20. These retain the established navigation and controller comparison allowances while explicitly applying them to the final architecture and historical comparator.
- Describe final versus replay as an integral-controller practical-benefit screen, separately for FaultOnly, FaultActuator and Combined: mean post-boundary tracking improvement at least .010 m and upper paired difference limit strictly below zero. This inherits the earlier practical-effect scale; it is not a new safety threshold or authorization to select another controller. General-disturbance Current results are reported separately.
- The .20 m post-boundary tracking level is a descriptive mission flag. It is not the numerical stability threshold and does not erase unfavorable continuous metrics.
- Preserve the host navigation timing criterion of per-run P99 strictly below 10 ms and logical history ≤2 MiB. Observed deadline feasibility additionally requires zero >10 ms navigation updates; report every overrun and maximum. No aggregate P99 can conceal a failed run or isolated deadline miss.

A positive matched acceptance conclusion requires all 30 planned finite complete pairs in that cell, with no numerical failure of either arm. An unmeasurable, missing or failed criterion is not a pass. The .03 m and 1.20 thresholds are not relaxed after outcomes. Structural-stress profiles have descriptive comparisons and the inherited flags, rather than newly invented post-hoc pass thresholds. See [protocol.json](../../manifests/evaluation/protocol.json) for the exact statistical and engineering specification.

## Failures, missing records and timing

Preserve every unsuccessful condition and every attempted ID. Numerical instability retains the existing nonfinite-state, 10 m maximum-deviation, and 1.2 rad true/estimated pitch guards. Export the error identifier, message and earliest available failure epoch, distinguishing numerical/physical instability, configuration failure, infrastructure interruption and missing output. Never rerun a numerical failure with altered settings, replace a seed, drop its row or report a partial trajectory as a completed mission. Infrastructure-only recovery must use the identical frozen source/configuration/seed, preserve all attempts and take the first valid deterministic completion; conflicting completions require investigation rather than favorable selection.

Continuous contrasts use finite complete pairs only, with exclusions listed and labeled as conditional on completion. Do not impute finite performance for failed or missing cases. Event reporting includes completed-case probabilities alongside scheduled-denominator bounds: count unknown cases both as events and as non-events, and report run-failure rates on all planned jobs. A failed or missing run is never assumed to be healthy, alarm-free or correctly isolated. Missing expected rows block a complete-dataset conclusion and all affected positive criterion decisions.

Primary computational timing is instrumented host MATLAB navigation latency at 100 Hz, including initialization, admission/replay and the existing history-byte measurement. Report per-run mean/P95/P99/max using nearest-rank quantiles, every update exceeding 10 ms, all replay calls and peak logical history bytes. Main parallel-shard timings are shared-host characterization. Preserve MATLAB release, operating system, processor, thread setting, concurrent process count, instrumentation scope and wall-clock session records.

After separate execution approval, a serial timing supplement may replay the final arm's retained tapes from seeds 9201, 9202 and 9203 in Healthy, Transport and Combined. It times **only the arrival and acquisition-replay modes of the same 15-state ESKF**, with a shared recorded packet history and initial prior. It does not time historical/model navigation or compare distinct closed-loop trajectories. This uses no new random draws or additional plant simulations. Each tape must contain the frozen navigation calibration and initial belief state/covariance, integration/IMU clocks, .70 s horizon, every IMU packet including epoch zero, and every delivered aiding envelope with values, covariance, physical ID, and acquisition/arrival ticks and times. These ESKF modes use no commanded-wrench or estimated-health input. A dynamics-driven historical/model serial benchmark would additionally require causal interval/endpoint nominal wrench and prior estimated-health history, and is excluded from this supplement.

For each tape, retain a separate untimed state/covariance/innovation/counter reference for each mode. Warm up by one untimed traversal per mode per tape, then run two timed repetitions, arrival then replay followed by replay then arrival; reverse the initial method order on middle seed 9202. Require exact non-timing equality to the respective mode's reference on every timed repeat, without requiring different timing modes to produce equal estimates. Controller timing is a separate 50 Hz scope; an existing regulator timer excludes allocation and cannot be labeled the full controller-plus-allocator stack unless separately instrumented. Do not claim embedded hard real-time guarantees from host MATLAB timing.

Preserve acquisition/arrival IDs and timestamps, unique innovation records, decision traces where recorded, covariance/error quantities needed to verify consistency, and the replay tapes used for serial timing. Plant truth in evaluator logs is permitted for scoring and prohibited from online modules. Report any unavailable raw quantities as verification limitations, not as independently reconstructed checks.

## Resource estimate

The planning anchor is the completed 144-case controller-development table, not any reserved draw. Its mission runtimes have mean 5.9575 s, median 5.7983 s and observed maximum 9.6565 s. The grouped runtime cells are preserved in [development_summary.csv](../../results/stage_e/development_summary.csv); the median comes from the corresponding 144 development run records.

Naively assigning 1,200 missions to four independent single-computation-thread MATLAB processes gives about **30 minutes** at that development mean, or **48 minutes** if every mission took the observed development maximum. These are planning extrapolations, not bounds: the historical/model arm mix differs, shared-host load changes, and the observed maximum is not a worst-case execution guarantee. Additional time is required for MATLAB startup, data storage, statistical analysis and serial timing. These estimates establish no RAM-capacity or real-time guarantee. The simulations require base MATLAB.

## Limitations



The claims remain simulation-only. This design does not establish hardware validation, embedded hard real-time feasibility, reliable individual fault isolation under uncertainty, a novel navigation algorithm, or robust fault-tolerant control beyond the measured conditions.
