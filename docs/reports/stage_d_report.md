# Actuator mismatch, diagnostic information and replay timing

The IMU-driven ESKF with acquisition-time replay remains the navigation reference. This study examines probe cost, replay timing, and why the fault detector mistakes healthy actuator-model error for lost thruster effectiveness. Navigation consistency, fault isolation, and the feasibility of accommodating a net wrench deficit are separate questions.

The study reused the six structural-mismatch development draws for mechanisms and used a separate ten-draw development cohort for the corrective monitoring-only comparison. The hardware and sensor draws, estimator, trajectory, gains and nominal allocation were held fixed within the probe and detector comparisons. Results labelled true-state or realized-wrench use are offline interventions or attribution calculations. The controller and allocator use nominal effectiveness throughout the normal E runs.  · [Reproducibility](../reproducibility.md)

## D1 · Excitation costs and diagnostic information

| Fixed probe | Matched squared commanded thrust, N²·s | Matched squared produced thrust, N²·s | Matched null-space command effort, N²·s | Matched post-onset RMSE, m | Correct first isolation, matched | Correct first isolation, transport |
|---|---:|---:|---:|---:|---:|---:|
| 20 N | 113,689 | 79,713 | 52,041 | .07989 | 6/6 | 6/6 |
| 12 N | 79,900 | 52,275 | 18,737 | .07983 | 6/6 | 5/6 |
| 0 N | 60,826 | 36,787 | 1 | .07978 | 2/6 | 4/6 |

The 12 N probe saved 27,438 N²·s of matched produced effort relative to 20 N (paired 95% interval 27,370–27,497). The produced-thrust null-space component accounted for approximately 96% of that difference. Squared thrust characterizes mechanical actuation effort. Converting it to electrical energy would require drive and propeller measurements. The 12 N policy passed the unchanged matched tracking, effort and command-rate margins on these six draws, but produced one wrong isolation under delayed and lost aiding. Turning the probe off largely removed the nominal null-space command and missed four matched faults. The nominal rank gate was met at about 80% of eligible matched epochs with the 20 N probe and only 5.6% with zero excitation. The same healthy strong actuator mismatch triggered false alarms on all six seeds at every amplitude. In the matched faulted traces the mean later T2 lead over the strongest competing hypothesis fell from 1.123 at 20 N to .848 at 12 N and .356 at 0 N. A lower effort result alone does not justify removing excitation. Use 20 N as the diagnosis-development reference under the tested conditions. [Probe decomposition and paired results](stage_d_probe.md) · [Unchanged matched criteria](../../results/stage_d/probe_matched_gates.csv)

## D2 · Desktop replay timing

The isolated host completed six cold sweeps and 96 warmed sweeps on the captured development packet streams. All 24 warmed frozen sweeps met the 10 ms P99 limit and had zero late calls. The worst warmed frozen P99 and maximum epoch were 4.546 and 7.654 ms. The three cold frozen sweeps produced 19 deadline misses, 12 with zero late replay, and the maximum was 29.468 ms. The launch-to-batch and filter-initialization measurements are separate from the first-epoch estimator time. Recompute on long acquisition delays dominates the warmed transport tail. Per-call memory lookup cost about 0.103 ms on average in both profiles. An empty-arrival shortcut changed little beyond removing that lookup and was withdrawn.

The delivered replay can optionally skip byte instrumentation for a separate algorithm timing measurement. It retains the same ring, admission checks, chronology and covariance equations. Archived and new history, including acceptance and innovations, matched at every compared epoch. The original shared-host timing failures still stand. The isolated desktop run establishes neither embedded timing nor a hard worst-case deadline. [Timing study and regression](stage_d_timing.md) · [Cold and warmed timing data](../../results/effort_timing/timing)

## D3 · Individual actuator diagnosis

Lag, dead-zone and exponent ablations used one strong perturbation at a time. The other two perturbations were set to their nominal values. C and E share nominal allocation and the same fault detector code. C uses the existing model-driven filter. E uses the inertial filter and replay. The baseline StageAGuarded results are preserved separately because its health feedback and allocation differ.

| Perturbation | Healthy alarms, C / E | False alarms before fault onset, C / E | Correct first isolation, C / E | E pre-onset physical wrench prediction RMS |
|---|---:|---:|---:|---:|
| Matched | 0/6 / 0/6 | 0/6 / 0/6 | 6/6 / 6/6 | .000 |
| Lag only | 0/6 / 0/6 | 0/6 / 0/6 | 5/6 / 6/6 | .038 |
| Dead zone only | 6/6 / 6/6 | 6/6 / 6/6 | 0/6 / 0/6 | .169 |
| Exponent only | 6/6 / 6/6 | 6/6 / 6/6 | 0/6 / 0/6 | .220 |
| Full actuator | 6/6 / 6/6 | 6/6 / 6/6 | 0/6 / 0/6 | .368 |
| Actuator and transport | 6/6 / 6/6 | 6/6 / 6/6 | 0/6 / 0/6 | .366 |
| All-family combined | 6/6 / 6/6 | 6/6 / 6/6 | 0/6 / 0/6 | .381 |

The wrench column uses the allocator's six engineering scales. The dead zone and nonlinear static mapping were each sufficient to cause early false latches. The lag ablation changed direction-dependent force, but it produced no healthy false alarm on these histories. With full actuator mismatch, the offline common shaft slope dropped from 1.00 to .523, with forward and reverse slopes .539 and .291. The mean correlation of absolute shaft error with command magnitude was .898. The correlation with one-IMU-interval absolute command increment was −.053. These are descriptive correlations along the controlled trajectory. They are consistent with the separately imposed static perturbations.

The E observer residual rose from .048 matched to .379 under full actuator mismatch, and differed from the low-pass physical wrench prediction residual by .047 RMS under mismatch. The nominal minimum singular value and mean lead gap rose from .363 and .023 to .521 and .308, respectively. The wrong hypothesis can therefore win more confidently under model error. With dead-zone or exponent mismatch, the true T2 hypothesis led in 98% and over 99% of the later decisions, respectively, but the first false alarm before fault onset blocked revision. In full actuator mismatch it still led on 71% of later decisions. E left the true faulted T2 at estimated health 1.00 in those three conditions, versus about .299 matched for a simulated true .30. Environmental mismatch added disagreement between the observer and the physical wrench residual. Full all-family E pre-onset observer-minus-physical RMS was .254. [Root cause and literature](stage_d_root_cause.md) · [Mechanism summaries](../../results/stage_d/mechanism_summary.csv) · [Individual mechanism records](../../results/stage_d/mechanisms.csv)

### Which parameters can be distinguished?

The six analyzed 2.4 s sensor windows jointly include initial-state and bias uncertainty, individual thruster effectiveness, shared or independent lag, dead zone, exponent, common gain and disturbance directions. The Jacobian is whitened by the existing IMU and aiding noise, and free initial navigation, shaft and bias directions are projected out. Effectiveness-only rank is 8. The larger shared-model Jacobian with free common gain has rank 22/23, and the conditional effectiveness matrix rank is 7/8. A common gain is physically indistinguishable from a common change in effectiveness because only their products reach the wrench. Noise-weighted sensitivity remains ill-conditioned, and the directional finite-difference checks matched to better than 0.01% relative error.

At the strong mismatch linearization points, sharing nuisance parameters reduced the local T2-versus-nearest-alternative distance for a linearized 70% loss from 77–139 to 21–27 in whitened stacked measurement coordinates. It remained nonzero with eight separate free lags. This supports relative single-loss discrimination under the tested motion and restricted nuisance model. It leaves absolute common loss unidentified and says little about steady operation or a larger unmodeled actuator family. A known-shape local healthy tangent removed 78–87% of the physical residual norm in three observed strong-mismatch windows. That is offline evidence for one healthy competitor. The tested monitoring-only comparator uses a uniform lag direction without the injected channel pattern. [Derivation and checks](stage_d_identifiability.md) · [Singular values](../../results/stage_d/sensitivity/spectra.csv) · [Pairwise separation](../../results/stage_d/sensitivity/separation.csv)

## D4 · Restricted healthy nuisance competitor


| Profile | Healthy false alarms, frozen → candidate | Faulted pre-onset, frozen → candidate | Correct first isolation, frozen → candidate | Wrong post-onset, frozen → candidate | No latch, both |
|---|---:|---:|---:|---:|---:|
| Matched | 0 → 0 | 0 → 0 | 10 → 9 | 0 → 1 | 0 |
| Strong actuator | 10 → 0 | 10 → 0 | 0 → 4 | 0 → 6 | 0 |
| All-family combined | 10 → 4 | 10 → 4 | 0 → 1 | 0 → 5 | 0 |

Each cell used ten runs. For candidate correct isolation under strong actuator mismatch, 4/10 gives a 95% Wilson interval of 0.168–0.687. The 0/10 healthy false-alarm estimate in this profile has an upper Wilson limit of .278. Fewer healthy false alarms still left unreliable post-fault attribution. The paired increase in correct isolation was 0.40 (95% bootstrap interval 0.10–0.70), alongside a 0.60 increase in wrong post-onset first latches (0.30–0.90). In matched operation the candidate even replaced a correct T2 latch with T4 on one draw. In the combined profile it still latched falsely before onset in four draws. Mean correct-isolation delays for the candidate were 2.30 s matched (nine cases), 1.98 s actuator (four) and 1.90 s combined (one). The frozen observer averaged 2.08 s on ten matched correct detections. Compare timing across detectors conditional on common correctly isolated draws when assessing latency. Intervals apply to the stochastic draws at fixed perturbation settings and the same T2 fault, severity, onset and mission.

The candidate later ranked T2 highest in 96.7% and 98.9% of decisions in faulted actuator and combined runs. This gap between late-window ranking and correct first latch identifies a post-onset decision problem in addition to healthy false alarms. Averaging over a window that spans the onset and treating three highly overlapping windows as a persistent event can favor a transient alternative. The evidence does not establish reliability of a revisable decision rule. No second correction was tested. Neither fault detector alters closed-loop tracking, navigation or allocation. Their exported tracking and navigation histories are the same records. The exported timing measures the shared navigation path. [Event intervals](../../results/stage_d/detector_events.csv) · [Independent statistics](stage_d_statistics.md)

## D5 · Residual tracking-error attribution

| Faulted E condition | Post-onset estimated-state control RMSE, m | Offline true-state control RMSE, m | Paired change with true-state control, m (95% CI) |
|---|---:|---:|---|
| Matched | .0799 | .0378 | −.0421 [−.0526, −.0316] |
| Strong actuator | .1242 | .1022 | −.0219 [−.0348, −.0048] |
| All-family combined | .1232 | .0941 | −.0291 [−.0394, −.0167] |

The offline control substitution isolates the effect of using estimated navigation in the feedback loop, including changes to the commands and trajectory. The observer continues to receive only the estimate. With true feedback, actuator mismatch still adds .0644 m relative to matched true feedback. This is a controlled indication of a non-navigation limitation. With ordinary estimated-state control, lag alone added .0001 m to matched tracking (paired interval −.0001 to .0005 m). The dead zone and exponent added .0142 and .0271 m, respectively. The combined static and dynamic actuator perturbations added .0443 m (.0303 to .0577). The ablations are nonlinear closed-loop comparisons, so individual differences need not sum to the full difference.

Under full actuator mismatch the scaled post-onset requested-minus-applied wrench RMS was .703. Its terms included .013 of nominal allocation residual, .053 between commanded and nominal shaft wrench, .402 from actuator response-model error, and .361 attributable to the injected loss acting on the realized shaft forces. These are RMS norms of vector components with nonzero cross terms. They do not add arithmetically. Under matched actuator dynamics the physical response-model component vanished while the loss term remained .319. The full actuator setting had zero static saturation in all six E runs. The predicted allocation already closely follows the request in the nominal geometry, while the plant produces a different wrench. This separates a physical actuation deficit from failed numerical optimization. The controls leave bandwidth limits and the attainable post-fault wrench at the requested command rates unresolved. Healthy/faulted full-run contrasts also include the nominal USBL outage in the faulted profile. [Mechanism and oracle pairs](../../results/stage_d/mechanism_pairs.csv) · [Run-level wrench decomposition](../../results/stage_d/mechanisms.csv)

## Engineering conclusions

**Investigate passive fault accommodation without requiring exact fault identification.** The residual tracking penalty persists with accurate feedback and appears alongside a large physical wrench deficit. This justifies studying whether a net-wrench estimate is useful within the actuator capability and control bandwidth. It does not select a disturbance observer or establish that such compensation improves tracking. Preserve the navigation reference and keep individual diagnosis without control feedback. The present evidence cannot support active fault-dependent allocation or rule out a distinct future telemetry-assisted design.

Both mathematical and experimental results show where the diagnosis model is ambiguous and where the proposed comparison still fails. The original and navigation regression suites passed 30 and 13 groups, respectively. New checks verified preserved replay histories and causal fault-diagnosis scoring. Earlier fault-detection, robustness and navigation evidence remains archived. Inspection of the actuator-study configuration displayed a legacy reserved-seed declaration. No reserved draw was run, and no holdout result was used. [Independent verification](../verification/stage_d_audit.md) · Legacy regression (research archive) · Replay regression (research archive) · Fault detector regression (research archive)
