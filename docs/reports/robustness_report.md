# AUV structural-mismatch robustness

**Recommendation.** Preserve `StageAGuarded` as the candidate for the matched model and the tested current and hydrodynamic variations. It usually tracked better than V1 in those profiles and used less squared thrust and lower command rates. Substantial actuator mismatch remains a blocker for both versions. Both latched false faults before injection in every moderate and strong actuator run. StageAGuarded's largest tracking degradation came from delayed and lost aiding measurements, even though it continued to isolate T2.

## Evaluation setup

The comparison uses the corrected V1 and StageAGuarded online configurations. The compared configurations and mismatch profiles were specified before simulation. The six seed draws, 8501–8506, were matched across arms and reused across conditions. They give six independent draws within a profile, even when that profile appears in multiple scenarios. Reserved seeds 9201–9230 were not used.

The 360 comparison runs cover the A healthy and E faulted scenarios for every profile. E uses a 70% loss on T2 at 15 s and a USBL acquisition blackout from 22 to 27 s. An additional 24 faulted runs remove only observer-derived wrench and wrench uncertainty from the StageAGuarded EKF, to assess that navigation change in closed loop. The condition-specific intervals bootstrap the six seeds and keep the seed pairs together when estimating between-arm differences. Event rates describe this development sample. The small cell sizes limit rate precision and neither pooling cells nor reusing seeds in another family creates additional independent draws.

[Declared levels and case design](../protocols/robustness_protocol.md) · [Profiles and seed matrix](../../results/robustness/manifest.csv)

## Plant and timing

All-zero mismatch routes through the historical plant and delivery path. The true current, drag terms, shaft parameters, packet-loss draws and transport delay remain inside the simulator. The online estimator, observer and controller continue receiving the nominal configuration. The packet supplied to the EKF contains only values that have arrived by the current update. A delayed aid is processed at arrival using the nominal filter, which has no delayed-state correction. The IMU arrives synchronously for all profiles. A USBL fix acquired before the original outage can still arrive during the outage, and a missing acquisition can never create a fix.

The hydrodynamic perturbation applies positive diagonal quadratic-drag multipliers and extra cross-axis drag opposing the relative flow. The cross-axis resisting wrench is the transpose of the projection matrix applied to each signed squared projection, multiplied by the coupling coefficient. Its opposing power is minus the coefficient times the sum of the cubed magnitudes of those projections, so the term is dissipative. The time-varying, spatially uniform current enters relative flow and provides an added-mass correction from the current acceleration expressed in body coordinates. Current and shaft dynamics are evaluated at each RK4 stage.

The perturbed thrust map clips the request to its asymmetric limits, removes its equivalent-thrust dead zone and applies a monotonic exponent to the remaining normalized request. The map reaches the original endpoints. The per-thruster shaft lag follows that target subject to the existing slew limit, and the imposed effectiveness still multiplies the resulting shaft force. Quadratic drag coupling, delayed delivery, dead-zone shape and flow rates are illustrative parameterizations for simulation stress tests.

## Matched-model regression

All 30 MATLAB validation groups passed. All five explicitly disabled mismatch runs reproduced their current default-path V1 trajectories and metrics bit for bit, excluding wall-clock runtime. Against the historical archive, 52 of 150 trajectory fields were bit-identical and all trajectory fields and common numeric metrics were within the established tolerance of `1e-8 + 1e-10 * max(abs(archivedValue))`. Tests also verified negative incremental drag power, the added-mass current derivative, actuator dead-zone and thrust endpoints, and delivery timing and loss reproducibility. Validation log (research archive)

## Measured outcomes

All 384 development runs finished with zero failures under the finite-state and Euler-angle guards. The table shows the six-seed means for faulted runs in the matched and strong profiles. "Correct" means the first latch was T2 after the fault onset. The absolute RMSE covers the full trajectory.

| Profile | V1 full / post-fault RMSE (m) | StageAGuarded full / post-fault RMSE (m) | V1 / StageAGuarded estimated position RMSE (m) | V1 / StageAGuarded NEES | Correct V1 / StageAGuarded |
|---|---:|---:|---:|---:|---:|
| Matched | 0.1046 / 0.1071 | 0.0854 / 0.0767 | 0.0876 / 0.0736 | 161 / 65 | 6/6 / 6/6 |
| Hydrodynamics strong | 0.1323 / 0.1423 | 0.1139 / 0.1154 | 0.1096 / 0.0938 | 805 / 685 | 5/6 / 5/6 |
| Actuator strong | 0.1475 / 0.1553 | 0.1419 / 0.1415 | 0.1261 / 0.1152 | 2,189 / 3,116 | 0/6 / 0/6 |
| Current strong | 0.0902 / 0.0803 | 0.0846 / 0.0737 | 0.0700 / 0.0708 | 348 / 257 | 6/6 / 6/6 |
| Sensors strong | 0.3350 / 0.3666 | 0.3048 / 0.3212 | 0.3290 / 0.3092 | 554 / 135 | 6/6 / 6/6 |
| Combined strong | 0.2903 / 0.3025 | 0.2908 / 0.2986 | 0.3134 / 0.3202 | 2,985 / 3,406 | 0/6 / 0/6 |

Across the 90 faulted comparison runs per version, V1 and StageAGuarded each had 59 correct isolations. V1 had three wrong post-onset isolations and 28 pre-onset false latches. StageAGuarded had two and 29 respectively. Neither version had a missed detection with no latch. In their 90 healthy runs, V1 had 28 false alarms and StageAGuarded had 29. Healthy and faulted rows with the same false alarm before fault onset reuse the same early history, so these counts do not add independent evidence. The worst post-fault RMSE was 0.481 m in V1 and 0.387 m in StageAGuarded, both with strong sensor mismatch. The worst instantaneous position deviations in faulted runs were 0.700 m and 0.534 m respectively.

The matched StageAGuarded post-fault RMSE improvement over V1 was 0.0304 m (95% paired bootstrap interval 0.0153–0.0493 m). Under strong sensor mismatch it was 0.0454 m (0.0225–0.0699 m), while both versions exceeded the 0.20 m tracking flag in all six runs. For strong combined mismatch, the improvement was 0.0039 m (−0.0140 to +0.0220 m). The strong actuator case did not provide a clear tracking advantage, and StageAGuarded's mean NEES was 927 higher than V1's (729–1,139).

StageAGuarded used less squared produced thrust and had lower RMS command rate in every profile's faulted six-seed mean. The matched faulted means were 65,696 versus 111,909 N²·s, and 185 versus 249 N/s. In strong combined mismatch the corresponding values were 60,333 versus 80,260 N²·s and 236 versus 279 N/s. Squared thrust measures actuation effort. The highest saturation in any comparison run was 0.93% of command samples in V1 and 0.23% in StageAGuarded. Nominal command bounds were rarely active in the traces that lost isolation.

The faulted matched mean detection delays were 1.27 s for V1 and 1.28 s for StageAGuarded. Strong sensor mismatch gave 1.10 s and 1.07 s. Delay is inapplicable when a false alarm before fault onset blocks the expected fault decision. The summary CSV gives conditional correct-isolation delay, NIS by stream, post-onset NEES, attitude and position estimation errors, command limits and worst runs. The reported NEES elevations indicate poor consistency on these simulations, even where tracking stayed within the 0.20 m flag.

[All 384 run rows](../../results/robustness/runs.csv) · [Aggregated metrics](../../results/robustness/summary.csv) · [Fault outcome counts and denominators](../../results/robustness/fault_outcomes.csv) · [Paired intervals](../../results/robustness/paired_summary.csv) · [Degradation from matched](../../results/robustness/degradation_vs_matched.csv)

## Dominant failure modes

**Tracking is most sensitive to sensor transport in this design.** StageAGuarded's post-fault RMSE rose from 0.077 m matched to 0.105, 0.184 and 0.321 m as sensor mismatch increased. In the strong sensor-only case on seed 8502, 724 DVL and 54 USBL updates arrived in E, compared with 801 and 71 on the matched schedule. Those arrivals were 120 ms and 600 ms old, respectively. Both detectors still correctly latched T2. The StageAGuarded mean estimation position RMSE rose from 0.074 to 0.309 m, consistent with a filter updating its current state using old aiding measurements. Because delay and packet loss increase together within this family, the experiment does not identify the separate contribution of each. The 0.20 m flag was already exceeded in one StageAGuarded moderate sensor run and every strong sensor run. Combined mismatch exceeded it in two of six moderate and six of six strong runs.

**Actuator mismatch most damaged consistency and identification among the single families.** At the mild level StageAGuarded false-latched before onset in five of six faulted runs and selected a wrong thruster after onset in the remaining run. V1 false-latched in four and selected a wrong thruster in two. Both versions false-latched before the real fault in every moderate and strong actuator run, and in every combined run. Both also false-latched in every moderate and strong healthy actuator run. The StageAGuarded strong actuator E trace on seed 8502 shows a 30.6 N RMS shaft mismatch and 40.0 N RMS applied-force prediction error before onset, with a T1 latch at 3.70 s. In strong combined mismatch on seed 8506, StageAGuarded and its nominal-wrench ablation both latch T7 at 2.60 s, over 12 s before injection. Their identical early scores show that observer-to-EKF wrench feedback is unnecessary to trigger this failure. The unmodelled command-to-thrust dynamics generate residuals the single persistent loss detector attributes to a failed thruster. The irreversible latch blocks a later correct response.

Current-only variation raised StageAGuarded strong mean NEES to 257, with correct isolation in 6/6 and mean tracking RMSE near the matched value. Strong hydrodynamics produced one wrong isolation in each system and mean NEES above 680. In the StageAGuarded example on seed 8504 the pre-onset shaft model error was zero and the detector latched T1 at 15.70 s. V1 isolated T2 with the same seed and hydrodynamic parameters. This supplies a counterexample to treating thrust modelling as the only source of fault-identification error.

## Value of fault-aware prediction

The matched-model ablation isolates the large benefit of observer-derived wrench feedback in StageAGuarded: mean NEES fell from 226 to 65 and post-fault RMSE from 0.1385 to 0.0767 m. Under actuator moderate, actuator strong and combined strong, feedback still reduced mean NEES by 88, 128 and 218 points relative to the same StageAGuarded controller with a nominal-wrench EKF. Absolute mean NEES remained 1,329, 3,116 and 3,406. In these three cells, none of the mean tracking deltas has a paired interval excluding zero, and neither version of the StageAGuarded EKF detected the injected fault correctly. Its ability to compensate a genuine fault depends on the validity of the observer's estimate. The full StageAGuarded controller worsened NEES relative to V1 under strong actuator and combined mismatch despite smaller command rates and lower effort.

The data support preserving the StageAGuarded reference configuration and documenting the unmodelled-actuator failure as a blocker for broader claims. An actuator mismatch can look like a fault before injection, a case that neither of the compared configurations handles. Corrective work on that mechanism requires separate approval. No controller, observer or EKF redesign followed these results.

[Representative wrench and sensor metrics](../../results/robustness/mechanism_summary.csv) · [Time histories](../../results/robustness/mechanism_traces.csv) · [Detector decisions](../../results/robustness/mechanism_decisions.csv)

## Figures and reproduction

The degradation curves use a shared matched reference and show all three levels for the single families. The combined curves connect the matched reference to the two prescribed combined levels. Missing mild combined points reflect the declared design.

[Tracking curves](../../figures/robustness/tracking_degradation.png) · [Consistency curves](../../figures/robustness/consistency_degradation.png) · [Fault isolation curves](../../figures/robustness/fault_isolation.png) · [Representative traces](../../figures/robustness/mechanism_traces.png)

```bash
matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('tests'); run_validation(fullfile('results','robustness','validation_execution.log'))"
for shard in 1 2 3 4 5 6; do
    matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('tests'); run_robustness($shard)"
done
matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('tests'); run_robustness; diagnose_robustness; plot_robustness"
```
