# Inertial navigation, acquisition-time replay and tracking

**Retain the IMU-driven filter and acquisition-time replay as the recommended navigation architecture. The complete system missed the prespecified effort and timing criteria.** Under strong actuator mismatch the new estimator substantially improved navigation consistency. The paired interval for its tracking improvement under that mismatch included zero. Under delayed and lost aiding, correcting packets at acquisition time improved both estimation and tracking. Neither change solved the thruster isolation problem.

## Experimental record

All 300 exploratory and 150 fresh development runs completed. Exploration crossed six reused seeds, ten profiles and five arms. Confirmation used 30 fresh seeds, ten per profile, with all five arms on each draw. Each simulation lasted 40 s. The faulted cases lost 70% of T2 effectiveness at 15 s and included the original USBL outage. Across arms the simulation matched initialization, acquisition noise, current, fault and packet schedules by seed. Closed-loop motion and measurement values can therefore diverge after the commands diverge. The reported intervals resample paired seed differences within profile. [Protocol](../protocols/stage_c_protocol.md) · [Raw run index](../../results/stage_c/runs.csv) · [Exploratory mechanisms](stage_c_development.md)

A and B reproduce the V1 and StageAGuarded reference configurations. Across 60 overlapping runs the checks found zero differences in the compared structural-mismatch outcomes. C uses the nominal-wrench legacy estimator and fixed nominal allocation. D uses the IMU-driven estimator and arrival-time aiding. E adds a 0.70 s acquisition-time replay horizon. C, D and E share controller gains, allocator constraints and a fixed probe. The C/D contrast includes changes in the process model, IMU treatment, state coordinates and angular rate supplied to the controller. D/E isolates the timing change. A/E and B/E include allocation-policy differences. [Baseline reconciliation](../../results/stage_c/baseline_pairs.csv) · [Arm definitions](../../experiments/stage_c/stage_c_case.m)

## Independent navigation comparison

Entries are means over ten independent seeds per profile. Tracking is 15–40 s 3-D position RMSE. NEES is full-state NEES divided by the appropriate state dimension.

| Profile | A tracking, m | B | C | D | E | C normalized NEES | D | E |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Matched fault | .0965 | .0729 | .1359 | .0681 | .0681 | 14.411 | .983 | .983 |
| Strong actuator mismatch | .1350 | .1304 | .1284 | .1186 | .1186 | 118.549 | .917 | .917 |
| Strong delayed and lost aiding | .3336 | .3025 | .3762 | .2598 | .0689 | 20.417 | 8.333 | .991 |

**Actuator uncertainty.** C to D reduced mean full-run position estimation RMSE by 0.0485 m (paired 95% interval −0.0700 to −0.0295 m for D−C). Common NED-position, NED-velocity and body-local attitude marginal NEES changed from 10.21, 3.31 and 176.07 to 2.35, 2.73 and 2.34, respectively, against three expected for each. The large change in attitude consistency survives the change in state dimension. D's 95% full-state ellipsoid contained truth at 98.7% of epochs on average. The mean D−C post-onset tracking difference was −0.0098 m (−0.0314 to +0.0109). In matched faulted operation D−C was −0.0678 m (−0.0858 to −0.0496). [Paired results](../../results/stage_c/paired_summary.csv) · [Common-coordinate mathematics](../verification/mathematical_audit.md)

**Aiding time.** Under strong transport mismatch, E−D post-onset tracking was −0.1909 m (−0.2136 to −0.1649). Position estimation RMSE decreased by 0.2139 m (0.1984 to 0.2259). Mean marginal position NEES fell from 52.02 to 2.98. Across all 42 zero-additional-delay D/E pairs in exploration, scientific outputs agreed exactly. That comparison includes loss-only and blackout cases. The independent cutoff oracle also reproduced the online state and covariance using the same arrived packets. These controls identify measurement age as the source of the replay gain in this experiment. [Navigation contrasts](../../figures/stage_c/navigation_contrasts.pdf) · [System contrasts](../../figures/stage_c/system_contrasts.pdf) · Validation diary (research archive)

Under delayed/lost aiding, E had mean DVL, pressure and USBL NIS of 3.001, 0.981 and 2.982 against dimensions 3, 1 and 3. Their 95% innovation ellipsoid coverages were 95.2%, 95.3% and 95.9%. Mean first-axis lag-one residual correlations were +.009, +.040 and −.041. Each physical packet contributes once at first processing. E evaluates the innovation at acquisition using the received history then available. Subsequent replays do not add statistical samples. Full-run velocity and attitude error RMS averaged 0.0191 m/s and 0.0239 rad. Accelerometer and gyro bias error RMS averaged 0.0243 m/s² and 0.00234 rad/s. The machine-readable summaries include every stream axis, bias, confidence-band statistic and run-level interval. [Arm summaries](../../results/stage_c/arm_summary.csv)

## Tracking cost and feasibility

| Matched criterion, E relative to B | Estimate | Paired 95% interval | Upper limit | Decision |
|---|---:|---:|---:|---|
| Post-onset tracking difference | −0.0048 m | −0.0201 to +0.0113 m | +0.030 m | Pass |
| Squared produced-thrust ratio | 1.238 | 1.222 to 1.253 | 1.20 | Fail |
| RMS command-rate ratio | 0.416 | 0.413 to 0.420 | 1.20 | Pass |

**Why matched thrust effort failed.** Mean squared produced thrust was 78,955 N²·s in E and 63,821 N²·s in B, a gap of 15,135 N²·s. Nine of ten paired E/B ratios exceeded 1.20. Mean squared command effort also rose from 83,724 to 111,842 N²·s even as RMS command rate dropped from 184.1 to 76.7 N/s. The additional effort therefore coincided with larger sustained commands and less command slew. Neither arm hit the static command bounds on these matched draws.

C, D and E all keep the 20 N probe and use nominal effectiveness in allocation. B uses its estimated effectiveness in navigation and allocation and decays the probe toward 4 N after the latch, with a 0.8 s time constant. All ten B runs latched correctly, at a mean 1.41 s after onset, so this policy applied over much of the post-onset window. The allocator includes a command-space term to track the probe, which can spend thrust on components along the nominal null-space modes. This policy difference explains why smoother commands can still carry higher effort. The run-level totals do not identify how much of the B/E gap comes from the probe, health-based allocation or the changed estimate. As controls, matched C already used 82,961 N²·s with fixed nominal allocation, and D and E had identical matched effort. The excess is a whole-system result under the frozen policy, with no evidence that replay itself caused it. Squared thrust measures actuator effort in N²·s. A conversion to battery energy would require a drive and propeller power model. [Raw arm outcomes](../../results/stage_c/runs.csv) · [Allocator](../../src/control/thrust_allocator.m) · [Matched criteria](../../results/stage_c/matched_criteria.csv)

E's mean full-run tracking RMSE was .0763, .1161 and .0878 m in matched, actuator and transport profiles. Mean attitude tracking RMSE was 3.80°, 6.43° and 3.68°. Static command saturation averaged zero in each. The largest instantaneous tracking deviation in a fresh E run was .4203 m in the transport profile. The worst-case table identifies the originating job for each reported extreme. [Worst cases](../../results/stage_c/worst_cases.csv)

**Computation.** E's largest persistent MATLAB history footprint was 267,494 bytes, below 2 MiB. In fresh transport runs, the mean of per-run estimator means, P95s and P99s was 1.09, 2.56 and 6.30 ms. Mean replay time per late-correction call, averaged by run, was 1.55 ms. The P99 criterion was not met in one of 30 fresh E runs. The hard-deadline criterion was not met with 127 calls above 10 ms. The largest, 689.993 ms, occurred at tick zero with zero replay time. The scope includes estimator calls and MATLAB buffer-size instrumentation under shared host load, and excludes plant and controller runtime. The measurements bound neither embedded latency nor transient memory. [Timing summaries](../../results/stage_c/timing_summary.csv) · [Individual overruns](../../results/stage_c/deadline_overruns.csv)

**Why one P99 exceeded 10 ms.** Seed 730003 in the strong transport profile took 10.583 ms at P99, with 49 deadline misses over 4,001 epochs. Its paired arrival-time arm D took 3.770 ms at P99 with five misses. Among E's 49 misses, 46 included replay, and 26 spent more than 10 ms in the replay section alone. Forty-two misses fell on the scheduled delivery grid for USBL packets, whose 0.60 s delay can require recomputing the 60 intervening IMU epochs and their aiding updates. This concentration implicates the bounded recomputation workload in the tail. The other nine transport E runs had P99s from 5.510 to 6.134 ms despite similar replay call counts. Three misses in seed 730003 had zero replay time. Together these records show that latency also varied under host execution. They do not isolate scheduler, initialization or instrumentation costs. No verified estimator or replay defect accounts for the timing criterion that was not met. [Failing run](../../results/stage_c/confirmation/730003_Transport_E.csv) · [Per-epoch misses](../../results/stage_c/confirmation/overruns/730003_Transport_E.csv) · [Paired arrival-time arm](../../results/stage_c/confirmation/730003_Transport_D.csv)

| Fresh E computational criterion | Observed | Pre-specified limit | Decision |
|---|---:|---:|---|
| Per-run P99 | 29/30 below threshold, worst 10.583 ms | Below 10 ms in every run | Fail |
| Hard deadline | 127 late calls | Zero late calls | Fail |
| Persistent logical buffer | 267,494 bytes peak | 2 MiB | Pass |

## Diagnosis and observability

E's first latch was correct on 10/10 matched draws, 0/10 actuator-mismatch draws and 9/10 delayed/lost-aid draws. Under actuator mismatch every latch preceded fault onset. The corresponding 95% Wilson interval for the correct-isolation probability at 0/10 runs extends to 0.278. All six exploratory healthy actuator-mismatch runs also raised false alarms. Feedback from a correct fault label was unnecessary for the measured navigation improvement. Independent drive sensing or a diagnostic experiment that distinguishes healthy actuator variation from a fault is still needed before active reconfiguration. [Event rates and intervals](../../results/stage_c/fault_outcomes.csv) · [Diagnosis figure](../../figures/stage_c/diagnosis.pdf)

Bottom-track DVL observes body velocity, pressure observes depth and USBL supplies intermittent absolute position. At ideal level hover, heading, vertical gyro bias and two tilt/horizontal-accelerometer-bias combinations are locally unobservable in the linearized model. Horizontal motion with absolute fixes can constrain course and aspects of heading and bias. Maneuver excitation and the timing of fixes determine how much information becomes available. Six-second blackouts in development tested drift and recovery on this trajectory. Low mean NEES during a helical descent does not establish hover heading observability. [Mathematical verification](../verification/mathematical_audit.md)

**Scientific contribution.** This study separates three effects on the same simulated inspection vehicle. Removing actuator dependence made navigation much less sensitive to healthy thrust-model error. Acquisition-time replay removed a distinct stale-measurement tracking penalty. Strong actuator mismatch still defeated diagnosis even with substantially better navigation. The ESKF and chronological replay are established methods. The measured dissociation, negative controls and quantified effort/timing costs constitute the contribution. [Fossen, discrete feedback ESKF for underwater vehicles](https://doi.org/10.1016/j.conengprac.2023.105603) · [Structural mismatch results](robustness_report.md)

Residual actuator-mismatch tracking error supports investigating its source, but the present comparisons cannot attribute it specifically to an uncompensated force or moment. There is insufficient evidence to select disturbance compensation. Before a submission claiming practical robustness, extend the evidence to other motions and fault types, calibrate sensor and actuator assumptions against physical data, test clocks and out-of-grid arrivals, measure target timing, and examine the effort cost on independent data. Ten draws per fresh profile limit tail and event-rate precision. The 30 fresh draws cover three faulted conditions. No fresh healthy or compound confirmation was conducted.

**Navigation recommendation.** Configuration E is the recommended navigation architecture for this simulator. Treat the complete E system as outside the specified effort and timing limits. The existing confirmation cohort remains independent evidence for the pre-specified comparison. The numerical results are unchanged.

## Validation

The simulation keeps the study configuration local. All five arms reproduced their reference non-timing histories under deterministic delay, loss, blackout and recovery after correcting unused callback metadata.

The final validation passed all 13 navigation validation groups and all 30 legacy groups.
