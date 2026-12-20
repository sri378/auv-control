# Thruster fault identifiability and isolation

## Seed 177 root cause

The first incorrect isolation in the matched V0–V6 demonstration was **V6**. The three-decision variant, `StageA`, uses V6 with a single persistence change. A second variant, `StageAGuarded`, also restores the 0.23 minimum loss gate.

| Configuration | Latched thruster | Latch time (s) | Post-fault tracking RMSE (m) |
|---|---:|---:|---:|
| V0 | 2 | 16.20 | 0.1254 |
| V1 | 2 | 16.20 | 0.1254 |
| V2 | 2 | 16.20 | 0.1037 |
| V3 | 2 | 16.20 | 0.1050 |
| V4 | 2 | 16.20 | 0.1050 |
| V5 | 2 | 16.20 | 0.1043 |
| Frozen V6 | 3 | 15.90 | 0.1814 |
| StageA | 2 | 16.20 | 0.1037 |

The injected loss was 70% on T2 at 15.00 s. V5 and V6 had identical hypothesis scores and residual inputs through the earlier V6 latch. V6 lowered the minimum fitted loss from 0.23 to 0.18 and reduced persistence from three to two consecutive qualifying decisions. The covariance and fault-aware wrench modifications had no pre-latch health estimate to apply, and the probe remained at 20 N through the decision.

| Time (s) | T2 score | T3 score | Leading fitted loss | Lead over second | V6 result |
|---|---:|---:|---:|---:|---|
| 15.70 | 0.000 | 0.253 | 0.131, T3 | 0.221 | Below the loss gate |
| 15.80 | 0.185 | 0.422 | 0.205, T3 | 0.237 | First qualifying T3 sample |
| 15.90 | 0.514 | 0.584 | 0.272, T3 | 0.0709 | Second qualifying sample latched T3 |
| 16.00 | 0.884 | 0.710 | 0.317, T2 | 0.174 | T2 leads, latch remains T3 |
| 16.20 | 1.556 | 0.521 | 0.461, T2 | 1.020 | T2 reaches three decisions, latch remains T3 |

The winning gap at 15.90 s cleared the 0.07 threshold by 0.00086. The latch immediately began assigning degradation to T3 and scheduling the excitation taper. At 15.90 s the T3 effectiveness estimate was already 0.944. The hardware-response model independently agreed with the simulated thrust shaft to within 2.44 × 10⁻⁶ N in this V6 run. The pre-latch applied-wrench error arose from assuming healthy effectiveness while fault evidence accumulated.

A replay with the logged estimates, measured IMU and identical predicted shaft history reproduced the observer decisions exactly. Substituting the true navigation state and biases offline while keeping the identical measured IMU and shaft history made T2 lead at 15.90 s by 0.318 and latch at 16.00 s. Replacing the IMU samples with noiseless samples after substituting truth gave the same T2 latch and a similar 15.90 s gap of 0.281. State/bias error in the inverse residual contributed materially to the transient ranking. Even the noiseless replay retained a small T3 lead at 15.80 s. The constant-loss fit spans both healthy and degraded samples before the window fills with post-fault data. Taken together, the evidence supports **a transient residual ranking error made persistent by the V6 qualification and latch policy**. It supplies no evidence of an actuator lag defect or a rank failure at the wrong decision. The wrong latch later changes navigation health, allocations and probing, so post-latch traces include coupled feedback.

[Detector decisions and fitted losses](../../results/stage_a/detector_trace.csv) · [V0–V6 metrics](../../results/stage_a/seed177_metrics.csv) · [Seed-177 diagnostic figure](../../figures/stage_a/seed177_latch.png)

## Finite-window identifiability

We reconstructed shaft thrust from the recorded produced thrust and the logged effectiveness for offline analysis. This removes actuator lag and rate error from the interpretation of sensitivity: each effectiveness column multiplies the lagged shaft force that was available to produce wrench. The input sequence and state trajectory are held fixed for local sensitivity calculations.

For 240 IMU samples over a 2.4 s window, the raw model stacks blocks \(B\operatorname{diag}(s_k)\). The observer variant applies the same 0.14 s low-pass filter and six engineering wrench scales as the detector, then removes each axis's window mean. The onset-gated variant multiplies each shaft input by the offline fault step before filtering, to contrast a known-onset hypothesis with the detector's constant-window regressor. The onboard algorithm never sees this onset. Singular values and separations use RMS normalization by \(\sqrt{240}\). The raw wrench scale mixes N and N·m.

The sensor model propagates local state sensitivities at the 5 ms plant tick and forms sensitivities at each IMU, DVL, depth and available USBL sample. It includes the immediate accelerometer wrench term and angular/linear motion accumulated through the vehicle dynamics. Sensor rows are whitened by the configured sensor noise standard deviations. Initial-state and constant IMU-bias directions are projected out by an SVD. The exported sensor information matrix is the resulting Gram matrix per IMU tick. This calculation conditions on the recorded commands, uses local dynamics and treats sensor noise as independent. It does not assign a white covariance to observer residuals, model process-noise correlations, or validate the detector score as a likelihood.

T2-versus-T3 separation is the RMS residual left after fitting a bounded [0,1] T3 loss to a 0.70 T2 loss. The reverse comparison is evaluated separately. Signed column correlation describes local collinearity, so a large negative correlation can still allow positive losses in the two thrusters to be distinguished. The instantaneous six-axis map has rank at most six. The **140 sampled matrices all had numerical rank eight** with the varying recorded inputs. This is evidence for finite-window identifiability on the sampled histories.

| Window and sensitivity | Rank | Minimum singular value | Condition no. | T2/T3 correlation | T2–T3 separation |
|---|---:|---:|---:|---:|---:|
| Nominal, 0 N probe, observer | 8 | 0.252 | 4.00 | −0.332 | 0.567 |
| Nominal, 12 N probe, observer | 8 | 0.359 | 6.04 | 0.194 | 1.229 |
| Nominal, 20 N probe, observer | 8 | 0.374 | 8.80 | 0.283 | 1.688 |
| Nominal, 0 N probe, sensor | 8 | 0.961 | 17.66 | −0.976 | 8.078 |
| Nominal, 12 N probe, sensor | 8 | 1.286 | 15.98 | −0.139 | 11.934 |
| Nominal, 20 N probe, sensor | 8 | 1.259 | 26.20 | 0.337 | 14.737 |
| V6 latch at 15.90 s, observer | 8 | 0.365 | 9.20 | 0.231 | 1.710 |
| V6 latch, sensor | 8 | 1.115 | 28.60 | 0.636 | 11.952 |
| V6 latch, onset-gated sensor | 8 | 1.048 | 18.76 | 0.170 | 11.134 |
| V6 at 21 s, tapered, observer | 8 | 0.379 | 4.77 | −0.246 | 1.096 |
| V6 at 21 s, retain 20 N, observer | 8 | 0.378 | 10.51 | 0.019 | 1.349 |

The V6 latch window's eight filtered singular values were 3.356, 2.887, 2.750, 2.031, 1.856, 1.572, 0.736, and 0.365. The weakest direction exceeded the detector gate of 0.23. Nominal 20 N excitation improved T2–T3 separation over 12 N and 0 N even though the minimum singular value or condition number did not improve monotonically. In the seed-177 fault runs, 0 N delayed correct isolation to 18.40 s, 12 N latched T3 at 15.80 s, and keeping 20 N after latch still latched T3 at 15.90 s. An earlier three-seed exercise also gave only one correct adaptive isolation with 12 N. The taper acts after the wrong decision. The 21 s taper comparison shows reduced T2–T3 separation and similar minimum singular values in the observer coordinates, after the two closed-loop trajectories have diverged.

[Sensitivity windows and all singular values](../../results/stage_a/sensitivity_windows.csv) · [All 28 pairwise column correlations](../../results/stage_a/column_correlations.csv) · [Information and Gram matrices](../../results/stage_a/information_matrices.csv) · [Sensitivity figure](../../figures/stage_a/sensitivity_and_excitation.png)

## Development protocol

Two narrow iterations were evaluated. The first changed only persistence. The second tested the additional loss gate because one remaining wrong decision qualified with a fitted loss of 0.185. Other persistent wrong decisions fitted losses up to 0.448. A higher loss gate alone cannot guarantee correct attribution. The 20 N pre-isolation probe, tactic of tapering after latch, plant parameters, estimator, control and allocation stayed fixed.

The first matched comparison used seeds 8301–8330. The second used 8361–8390 and compared both candidates with frozen V6. In each batch every version ran 30 healthy cases, 30 primary combined T2 fault cases, and 30 secondary cases split between 70% T3 loss and 45% T2 loss. Every version had 60 distinct fault histories built from 30 independent seed draws. Shared pre-fault histories and repeated conditions within a seed are kept together in pooled inference. The two batches retained all runs. The summaries give event counts, delay percentiles and worst outcomes. Continuous and paired 95% percentile bootstrap intervals resample whole seed clusters. Per-condition binomial intervals are Wilson intervals. Pooled Wilson bounds are for the chance of at least one event per seed and are distinguished from the per-fault event rate.

[First-batch rows](../../results/stage_a/development_runs.csv) · [First-batch paired intervals](../../results/stage_a/paired_summary.csv) · [Persistent wrong decisions](../../results/stage_a/persistent_failures.csv)

## Results and recommendation

**Preserve and recommend `StageAGuarded` for the subsequent robustness comparison.** It requires three consecutive qualifying decisions and a minimum fitted loss of 0.23. Its other parameters are V6's. The persistence-only change fixed seed 177 and reduced V6's wrong isolations from 7/60 to 5/60 on the first independent batch, without turning any previously correct decision into a miss or wrong isolation. The second batch is the comparison used to select the guard.

| Development batch and version | Correct isolation | Wrong isolation | Missed detection | False alarms, healthy / faulted | Failed runs |
|---|---:|---:|---:|---:|---:|
| 8301–8330 · V6 | 53/60 | 7/60 | 0/60 | 0/30 / 0/60 | 0/90 |
| 8301–8330 · StageA | 55/60 | 5/60 | 0/60 | 0/30 / 0/60 | 0/90 |
| 8361–8390 · V6 | 56/60 | 4/60 | 0/60 | 0/30 / 0/60 | 0/90 |
| 8361–8390 · StageA | 58/60 | 2/60 | 0/60 | 0/30 / 0/60 | 0/90 |
| 8361–8390 · StageAGuarded | 60/60 | 0/60 | 0/60 | 0/30 / 0/60 | 0/90 |

The guard corrected four V6 decisions and two persistence-only decisions on the second batch, with no reversals in correctness for those comparisons. All four V6 errors were in the primary T2 condition. Primary correct isolations increased from 26/30 to 30/30. The 95% Wilson upper bound for misisolation on the tested primary condition is 11.4% despite observing zero errors in 30 seeds. The same upper bound applies to the observed zero seed clusters with any error across the two fault cases. These are development estimates under the tested conditions.

| Faulted runs, second batch | V6 | StageA | StageAGuarded |
|---|---:|---:|---:|
| Mean post-fault position RMSE (m) | 0.06361 | 0.06360 | 0.06245 |
| Worst post-fault position RMSE (m) | 0.13335 | 0.13316 | 0.13297 |
| Mean position estimation RMSE (m) | 0.06836 | 0.06789 | 0.06701 |
| Mean attitude estimation RMSE (°) | 1.402 | 1.414 | 1.405 |
| Mean NEES, worst run mean in parentheses | 50.24 (255.98) | 49.50 (256.08) | 44.08 (109.20) |
| Mean NIS, IMU / DVL / depth / USBL | 2.803 / 1.705 / 0.988 / 3.087 | 2.811 / 1.733 / 0.988 / 3.086 | 2.811 / 1.734 / 0.987 / 3.082 |
| Detection delay mean / median / P90 / max (s) | 1.08 / 1.00 / 2.10 / 3.00 | 1.24 / 1.10 / 2.20 / 3.10 | 1.31 / 1.20 / 2.20 / 3.10 |
| Mean correct-isolation delay (s) | 1.104 | 1.253 | 1.310 |
| Mean squared produced thrust (N²·s) | 61,435 | 61,763 | 62,037 |
| Mean RMS command rate (N/s) | 184.07 | 184.38 | 184.44 |
| Worst instantaneous position deviation (m) | 0.3501 | 0.3501 | 0.3501 |

The paired guard-minus-V6 mean tracking change was −0.00116 m (95% seed-bootstrap interval [−0.00383, +0.00114] m). The mean detection delay increased by 0.23 s [0.16, 0.31], and by 0.075 s [0.033, 0.135] versus persistence alone. Mean NEES changed by −6.16 [−18.65, +4.18] relative to V6 and remained elevated relative to the ideal mean of 18. The guarded detector cost approximately 1% more squared produced thrust than V6 on the compared faulted runs. Healthy runs were identical across configurations in both cohorts. The selection is based on fewer wrong latches across matched development histories and the cost of applying the wrong effectiveness estimate. It carries a measured latency trade-off and uncertainty about the underlying rates.

The full MATLAB regression suite verified the frozen V6 reproduction, persistence-only correction and a fresh-development failure corrected by the loss guard. The fault-isolation study record comprises all 450 evaluation runs from the two development batches. The holdout seeds 9201–9230 were unused. No new mismatch plant or final evaluation was run.

[Second-batch rows](../../results/stage_a/guard_comparison/development_runs.csv) · [Second-batch detection intervals](../../results/stage_a/guard_comparison/detection_summary.csv) · [Second-batch paired intervals](../../results/stage_a/guard_comparison/paired_summary.csv) · Regression transcript (research archive)

### Reproduction

```bash
matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('tests'); stage_a_trace; stage_a_identifiability; plot_stage_a"
for shard in 1 2 3 4; do
    matlab -singleCompThread -batch "addpath('src'); setup_paths; run_stage_a($shard); run_stage_a($shard,'guard')"
done
matlab -singleCompThread -batch "addpath('src'); setup_paths; run_stage_a; run_stage_a(0,'guard'); stage_a_failure_trace"
matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('tests'); run_validation(fullfile('results','stage_a','validation_execution.log'))"
```
