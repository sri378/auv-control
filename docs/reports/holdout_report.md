# Final independent evaluation

The final architecture met all six matched tracking, squared produced-thrust and command-rate criteria against StageAGuarded in Healthy and FaultOnly. Bounded integral control met the practical tracking-improvement criterion in FaultOnly, FaultActuator and Combined. Acquisition-time replay gave the largest tracking and navigation gains when aiding was delayed. Every final run met the per-run P99 and logical history budgets, but four final runs had individual navigation deadline misses. The fault detector still produced false alarms before fault onset or in healthy runs under strong actuator mismatch.

## Execution and analysis

The final architecture was evaluated using the pre-specified independent holdout protocol. All 1,200 expected IDs completed exactly once: 30 distinct seeds, five architectures and eight scenarios, with 240 seed–scenario blocks and 960 paired contrasts across 32 scenario-level comparisons. No run failed its numerical guards and there were no missing, invalid or duplicate records. Simulations ran in MATLAB R2025b Update 4. Nine retained tapes were timed serially. [Holdout protocol](../protocols/evaluation_manifest.md) · [Individual run coverage](../../results/evaluation/analysis/reconciliation.csv)

Intervals below are the pre-specified 50,000-draw percentile intervals on same-seed pairs. Each cell has 30 complete pairs. Seeds repeat across scenarios and arms, so the study has 30 independent draws per cell. The stress comparisons are scenario-specific and exploratory. The analysis preserves individual values, finite denominators, median, extrema and worst IDs. [Paired seed values](../../results/evaluation/analysis/paired_seeds.csv) · [All contrasts](../../results/evaluation/analysis/paired_contrasts.csv) · [Absolute distributions](../../results/evaluation/analysis/arm_distributions.csv) · [Worst IDs](../../results/evaluation/analysis/worst_by_arm.csv)

## Position tracking

Mean 15–40 s position RMSE in metres, by arm. For healthy profiles 15 s is the scoring boundary.

| Scenario | Historical | Model | Arrival | Replay | Final |
|---|---:|---:|---:|---:|---:|
| Healthy | .0552 | .0552 | .0536 | .0536 | .0545 |
| FaultOnly | .0682 | .0875 | .0674 | .0674 | .0571 |
| HealthyActuator | .1055 | .1129 | .0976 | .0976 | .0592 |
| FaultActuator | .1222 | .1277 | .1294 | .1294 | .0683 |
| Hydro | .0674 | .0674 | .0650 | .0650 | .0540 |
| Current | .0624 | .0624 | .0572 | .0572 | .0553 |
| Transport | .2952 | .2952 | .2885 | .0619 | .0631 |
| Combined | .2753 | .2734 | .2306 | .1286 | .0777 |

Paired means and 95% intervals in metres. Negative differences favor the named candidate.

| Scenario | Arrival − Model | Replay − Arrival | Final − Replay | Final − Historical |
|---|---:|---:|---:|---:|
| Healthy | −.0017 [−.0034, +.0002] | 0 [0, 0] | +.0009 [+.0002, +.0016] | −.0007 [−.0024, +.0011] |
| FaultOnly | −.0200 [−.0298, −.0097] | 0 [0, 0] | −.0103 [−.0137, −.0068] | −.0111 [−.0168, −.0058] |
| HealthyActuator | −.0153 [−.0218, −.0098] | 0 [0, 0] | −.0384 [−.0435, −.0330] | −.0463 [−.0524, −.0406] |
| FaultActuator | +.0018 [−.0045, +.0081] | 0 [0, 0] | −.0611 [−.0662, −.0558] | −.0539 [−.0603, −.0474] |
| Hydro | −.0024 [−.0041, −.0006] | 0 [0, 0] | −.0109 [−.0138, −.0080] | −.0134 [−.0163, −.0102] |
| Current | −.0052 [−.0105, +.0001] | 0 [0, 0] | −.0020 [−.0055, +.0016] | −.0072 [−.0106, −.0035] |
| Transport | −.0067 [−.0092, −.0041] | −.2266 [−.2386, −.2142] | +.0012 [+.0003, +.0020] | −.2321 [−.2448, −.2191] |
| Combined | −.0428 [−.0496, −.0364] | −.1020 [−.1218, −.0818] | −.0509 [−.0569, −.0447] | −.1976 [−.2141, −.1813] |

Arrival versus model compares the navigation package, including angular-rate reconstruction. Replay versus arrival holds that adapter fixed. All 180 expected-zero controls matched on the scientific metrics and trajectory digests. Final versus replay isolates the bounded PI increment. Its FaultOnly mean cleared the .010 m screen by .00034 m. It achieved larger gains under fault plus mismatch, but slightly worsened tracking in Healthy and Transport. The Current interval includes zero. The whole-system historical contrast includes probe, allocation and estimator changes. [Tracking contrasts](../../figures/evaluation/01_tracking_contrasts.pdf) · [Tracking and navigation distributions](../../figures/evaluation/03_tracking_navigation_distributions.pdf)

The final arm recorded zero 0.20 m mission flags in 240 runs. Its worst post-boundary tracking RMSE was 0.1317 m in `eval_v1_9207_Combined_final`, and its largest instantaneous deviation was 0.4409 m in `eval_v1_9229_Combined_final`. The full matrix recorded 173 mission flags and a worst post-boundary RMSE of 0.3498 m in `eval_v1_9230_Combined_historical`. These are descriptive flags, separate from numerical completion. [Worst outcomes](../../results/evaluation/analysis/worst_by_arm.csv) · [Event rates](../../results/evaluation/analysis/event_rates.csv)

## Navigation consistency

Mean normalized NEES under HealthyActuator was 146.99 for model and 1.021 for arrival. Under FaultActuator it was 205.35 and 1.014. Arrival sharply improved model-based consistency under hydrodynamic and current mismatch as well. Under delayed aiding, acquisition-time replay reduced mean position-estimation RMS from .280 to .076 m in Transport and .288 to .079 m in Combined. The paired reductions were .2043 m [95% CI .1939, .2145] and .2092 m [.1985, .2197]. Mean normalized NEES changed from 8.49 to 0.997 in Transport and from 8.43 to 1.001 in Combined. The final arm's mean normalized NEES ranged from 0.993 to 1.011 across profiles. Mean scores near one do not establish covariance calibration in every coordinate. Full-state dimension differs across estimators. The common physical subspace scores, two-sided coverage, one-sided ellipsoid fractions, DVL/depth/USBL NIS and packet counts are available per profile and arm. [Absolute distributions](../../results/evaluation/analysis/arm_distributions.csv) · [Paired consistency](../../results/evaluation/analysis/paired_contrasts.csv)

## Engineering acceptance

Each matched component uses the upper paired 95% limit. Effort is time-integrated squared produced thrust in N²·s. Command variation is RMS command rate at 50 Hz. The two ratio estimates average within-seed final-to-historical ratios.

| Scenario | Criterion | Paired mean | 95% interval | Upper limit | Result |
|---|---|---:|---:|---:|---|
| Healthy | Tracking difference (m) | −.00075 | [−.00242, +.00107] | +.030 | PASS |
| Healthy | Produced-thrust effort ratio | .4163 | [.4124, .4203] | 1.20 | PASS |
| Healthy | Command-rate ratio | .2105 | [.2077, .2134] | 1.20 | PASS |
| FaultOnly | Tracking difference (m) | −.01113 | [−.01685, −.00575] | +.030 | PASS |
| FaultOnly | Produced-thrust effort ratio | .5647 | [.5588, .5715] | 1.20 | PASS |
| FaultOnly | Command-rate ratio | .2120 | [.2092, .2149] | 1.20 | PASS |

Absolute mean effort was 32,761 vs. 78,661 N²·s in Healthy and 35,536 vs. 62,962 N²·s in FaultOnly, final versus historical. Corresponding command rates were 39.0 vs. 185.5 N/s and 39.1 vs. 184.4 N/s. Under FaultActuator and Combined the integral arm used more squared produced thrust than replay alone, rising from 28,894 to 31,538 N²·s and from 34,770 to 37,445 N²·s, respectively. Squared thrust is an effort proxy. These measurements establish no electrical energy result. [Matched acceptance criteria](../../results/evaluation/analysis/matched_gates.csv) · [Acceptance figure](../../figures/evaluation/02_matched_gates.pdf)

| Criterion | Observed | Result |
|---|---|---|
| Matched engineering conjunction | All six components passed | PASS |
| PI practical benefit, FaultOnly | Mean reduction .01034 m, CI excludes zero | PASS |
| PI practical benefit, FaultActuator | Mean reduction .06110 m, CI excludes zero | PASS |
| PI practical benefit, Combined | Mean reduction .05088 m, CI excludes zero | PASS |
| Navigation P99 <10 ms | 1,200/1,200 pass; final worst 5.027 ms | PASS |
| Logical history ≤2 MiB | 1,200/1,200 pass; maximum 267,494 bytes | PASS |
| No navigation update >10 ms | 30 overruns in 13 runs, including 11 in four final runs | FAIL |

The worst shared-host update was 82.629 ms in `eval_v1_9201_Healthy_replay`. The worst final-arm update was 33.695 ms in `eval_v1_9201_Healthy_final`; its four runs with overruns were in Healthy, Current, Transport and Combined. The primary timing measurement starts at epoch zero and includes the navigation update, adapter and logical-byte instrumentation where applicable. Replay context and prior setup occur before the loop. The serial supplement measures that setup separately. Its P99 ranges were .353–.663 ms for arrival and .580–4.451 ms for replay. One 10.317 ms replay update occurred on Transport, seed 9202, repetition 2. Including separately measured initialization with the first epoch also flags an 11.445 ms Healthy first epoch. All 36 timed traversals exactly matched their corresponding untimed navigation reference. [All overruns](../../results/evaluation/analysis/navigation_overruns.csv) · [Navigation cost](../../figures/evaluation/05_navigation_cost.pdf) · [Serial logs and traces](../../results/evaluation/serial)

## Fault monitoring without control feedback

The final arm had healthy false alarms of 0/30 Healthy, 30/30 HealthyActuator, 3/30 Hydro, 5/30 Current and 0/30 Transport. In FaultOnly it correctly isolated T2 on 19/30 and failed to latch on 11/30, with neither wrong isolation nor a false alarm before fault onset. StageAGuarded correctly isolated 29/30 and wrongly isolated 1/30 in that profile. In both FaultActuator and Combined, all 30 final-arm runs latched before the fault. Those false alarms before fault onset remain failures. Correct-delay summaries include only eligible first latches, and paired delay uses only seeds eligible in both arms. Wilson intervals and scheduled-denominator rates are reported separately from navigation. Diagnostic predictions do not affect the final controller or allocation. [First-latch outcomes](../../figures/evaluation/04_first_latch_outcomes.pdf) · [Events and Wilson intervals](../../results/evaluation/analysis/event_rates.csv)

## Limitations

This is a simulation-only result covering the prescribed T2 degradation, trajectory and illustrative plant/transport stresses. The principal remaining engineering limitations are isolated host deadline misses and poor individual isolation under actuator mismatch. The historical whole-system performance comparison cannot separate all simultaneous policy changes. Full posterior and innovation covariance verification is limited to the retained serial subset. The [Independent results verification](../verification/evaluation_audit.md) records the checks and their coverage.

All individual result rows, paired and aggregate tables, timing data and figures are included. Full-rate histories and untimed serial references are retained in the research archive. The configuration was fixed before holdout testing.
