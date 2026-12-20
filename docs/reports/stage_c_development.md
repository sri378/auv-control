# Navigation and measurement-replay mechanism analysis

The 300 development records support two distinct improvements: inertial navigation removes the large consistency failure associated with a nominal wrench model, and acquisition-time replay removes the large tracking penalty from delayed aiding. Neither change repairs the single-loss diagnosis under actuator mismatch. The matched tracking result is compatible with the declared margin, but the matched produced-thrust effort criterion fails. These are exploratory findings on six reused draws, not independent confirmation or evidence of hard real-time feasibility.

This analysis uses only the atomic CSVs in [results/stage_c/development](../../results/stage_c/development), the [protocol](../protocols/stage_c_protocol.md), and prior reviews. All 300 expected seed/profile/arm combinations are present, unique and completed: seeds 8501–8506 × ten profiles × five arms. There are no incomplete pairs. No new simulation, configuration inspection or holdout access was used for this report. Within-profile intervals below are the 2.5th and 97.5th percentiles of the paired mean over all 6^6 equally likely whole-seed bootstrap resamples. Repeated profiles do not create new independent draws; the intervals are descriptive and unadjusted for multiple comparisons.

A is frozen V1; B is frozen StageAGuarded. C uses nominal-wrench navigation with unit health allocation, fixed 20 N probing and monitoring-only fault diagnosis. D replaces navigation with arrival-time inertial navigation; E adds the 0.70 s replay horizon. C–E retain the StageAGuarded gains and allocator objective. D/E also supply measured, bias-corrected angular rate through the controller adapter. Thus C–D is a closed-loop architecture comparison, including that interface change; D–E isolates the replay policy. B–E includes navigation, health feedback and probe-policy changes.

## Subgroup tracking and navigation

Entries are six-seed means. Tracking is the exported 15–40 s position RMSE, including healthy profiles where 15 s is a scoring boundary rather than a fault onset. Estimation RMSE is full-run position error. Smaller tracking error and distance of normalized NEES from one are desirable; a smaller NEES alone is not a consistency criterion.

| Profile | Tracking B / C / D / E (m) | Estimation B / E (m) | Normalized NEES B / E |
|---|---:|---:|---:|
| Healthy | .0584 / .0584 / .0596 / .0596 | .0618 / .0623 | 1.007 / 1.085 |
| Matched fault | .0767 / .1481 / .0799 / .0799 | .0736 / .0657 | 3.609 / 1.084 |
| Actuator | .1415 / .1486 / .1242 / .1242 | .1152 / .0687 | 173.088 / 1.096 |
| HealthyActuator | .0955 / .0829 / .0828 / .0828 | .0724 / .0639 | 123.439 / 1.104 |
| HydroCurrent | .0902 / .0936 / .0816 / .0816 | .0763 / .0655 | 22.773 / 1.082 |
| Delay | .3156 / .3758 / .2634 / .0836 | .3065 / .0736 | 9.487 / 1.080 |
| Loss | .0888 / .1742 / .0814 / .0814 | .0861 / .0721 | 3.744 / 1.079 |
| Transport | .3212 / .4122 / .2706 / .0857 | .3092 / .0799 | 7.499 / 1.074 |
| Compound | .3105 / .3226 / .2319 / .1267 | .3385 / .0836 | 151.592 / 1.090 |
| All-aid Outage | .2465 / .2465 / .1296 / .1296 | .1664 / .0965 | 1.000 / 1.104 |

The six-pair E−B tracking effects reconcile these subgroup means with their uncertainty:

| Profile | Mean E−B (m), paired 95% interval | Pairs with lower E error |
|---|---:|---:|
| Healthy | +.0012 [−.0009, +.0032] | 3/6 |
| Matched fault | +.0032 [−.0361, +.0272] | 1/6 |
| Actuator | −.0173 [−.0601, +.0157] | 2/6 |
| HealthyActuator | −.0127 [−.0194, −.0068] | 6/6 |
| HydroCurrent | −.0087 [−.0208, +.0034] | 4/6 |
| Delay | −.2320 [−.2736, −.2008] | 6/6 |
| Loss | −.0074 [−.0563, +.0248] | 2/6 |
| Transport | −.2355 [−.2650, −.2064] | 6/6 |
| Compound | −.1839 [−.2209, −.1371] | 6/6 |
| All-aid Outage | −.1168 [−.1524, −.0699] | 6/6 |

The matched mean hides marked heterogeneity: seed 8502 improves by .0920 m while the other five worsen by .0098–.0354 m. Actuator's favorable mean likewise rests on two improvements, including .1137 m on seed 8502. Neither supports a uniform tracking benefit. In contrast, the delayed and compound profiles improve on every pair.

## Delay, loss and replay

D and E have exactly equal exported scientific fields in every paired run of Healthy, Matched, Actuator, HealthyActuator, HydroCurrent, Loss and Outage, excluding runtime, instrumentation and history/replay counters. This includes navigation, tracking, diagnosis and effort. Zero-delay equality is a useful negative control: replay does not improve losses or recover absent measurements.

Delay alone produces almost the entire large transport penalty. E−D tracking is −.1799 m [−.2101, −.1530] for Delay and −.1850 m [−.2140, −.1559] for Transport, with six improvements in each. Delay's D/E estimation errors are .2877/.0736 m and normalized NEES 9.377/1.080; Transport's are .2912/.0799 m and 7.877/1.074. E's loss-only tracking remains .0015 m above matched, versus .0037 m for delay-only and .0058 m for combined transport. These are subgroup mean differences, not additive causal components: feedback changes realized trajectories, and delayed packets near the terminal boundary have not yet arrived.

Packet counts agree with that distinction. Mean DVL/USBL arrivals are 801/71 matched, 798/69 delay-only, 722.3/55.3 loss-only and 719.7/53.8 combined transport. The depth counts are 401 without delay and 400 with delay. Within a profile D/E see the same counts. For Transport, E's mean DVL/depth/USBL NIS is 2.933/.985/2.991, near the dimensions 3/1/3; D gives 3.269/.988/3.432. DVL axis lag-one correlations average approximately −.011/−.014/−.024 for E versus +.117/+.093/+.059 for D. Mean NIS alone would substantially understate D's state-consistency failure.

## Wrench independence, physical mismatch and diagnosis

Matched C worsens B tracking from .0767 to .1481 m when health feedback and adaptive probe policy are removed. D restores .0799 m without needing a fault label; E equals D here. Relative to C, E reduces matched position estimation error by .0582 m [−.0775, −.0418], and actuator estimation error by .0580 m [−.0839, −.0361]. These observations agree with the [prior nominal-wrench failure mechanism](robustness_report.md) and the independent [changed-wrench invariance and mathematical verification](../verification/mathematical_audit.md). The closed-loop records alone do not separate every controller-interface contribution.

Consistency improves in common comparison coordinates as well as in the dimension-normalized full state. Actuator B/E marginal position, velocity and attitude NEES are 12.57/2.98, 3.37/3.36 and 105.56/3.77; the reference mean for each three-dimensional marginal is three. Thus the benefit is chiefly position and attitude, not a universal reduction in every statistic. Actuator full-state central-band coverage rises from .0013 to .9386. E retains some elevated attitude/velocity NEES and does not demonstrate exact calibration. On Healthy, B is closer to one in full normalized NEES, while its velocity marginal is only 1.43 versus E's 3.32. Both overconfidence and underconfidence matter. The development fields named `NEES95`/`NIS95` measure the central 95% chi-square band, not the one-sided 95% confidence ellipsoid; those conventions must not be combined.

HydroCurrent jointly activates two physical families, so this cell cannot attribute their separate contributions. E's estimation error improves over C by .0087 m [−.0149, −.0032], and B's attitude NEES 62.90 falls to 3.68. Its tracking advantage over B remains uncertain. E correctly isolates all six, while B/C each have one wrong post-onset isolation, but six paired cases are weak evidence for a general identification improvement. Correct conditional delay increases from B's 1.32 s on five correct cases to E's 1.78 s on six; the denominators differ.

Navigation improvement does not solve actuator diagnosis. All five arms have 6/6 healthy false alarms in HealthyActuator and 6/6 false alarms before fault onset in each of Actuator and Compound. E therefore has no correct isolation in either faulted mismatch cell despite its near-unit normalized NEES. Keeping diagnosis without control feedback prevents these unsupported labels from changing E's health allocation; it does not qualify the labels for use.

Across the seven faulted profiles (42 runs per arm), A has 30 correct/12 pre-onset, B and C each 29 correct/1 wrong/12 pre-onset, D 25 correct/17 pre-onset, and E 30 correct/12 pre-onset. All have zero exported missed-isolation and unresolved-candidate events and zero revisions. Zero misses means all runs latched; it does not mean all faults were correctly identified. D's extra false alarms before fault onset are three Delay and two Transport cases; replay removes those five in E. Across the three healthy profiles (18 runs per arm), each arm has six false alarms, all in HealthyActuator. Healthy and faulted actuator rows share early histories and cannot be pooled as independent false-alarm trials. A zero-event cell of six still has a 39.0% Wilson 95% upper bound.

## Compound mismatch, all-aid outage and costs

Compound combines actuator and transport mismatch. Replay reduces E−D tracking by .1052 m [−.1563, −.0625] on all six pairs, and estimation error falls from .3022 to .0836 m. E remains worse than either matched or transport-only tracking, and all six diagnostic predictions remain false alarms before fault onset. The architecture tolerates this tested combination better without establishing general fault accommodation.

The 12–18 s all-aid acquisition outage is a healthy-plant experiment, distinct from the USBL-only outage included in every faulted profile. D/E equality shows its improvement over B comes from the inertial architecture rather than replay. E full-run tracking is .1172 m versus B's .2038 m; mean maximum deviation is .4051 versus .8704 m. E's worst individual peak is .5950 m, so the full-run mean does not establish uninterrupted close tracking during blackout. B's normalized NEES of 1.000 coexists with much larger error: uncertainty calibration and operational precision answer different questions. These summary records cannot establish blackout drift laws or recovery times.

At matched fault, B/C/E mean squared produced thrust is 65,696/83,865/79,713 N²·s; RMS command rate is 184.59/194.06/77.37 N/s. The six-pair E/B effort ratio averages 1.2147 [1.1873, 1.2440], exceeding the declared 1.20 upper-bound criterion. Equivalently E−1.20B is +878 N²·s [−869, +2730]. The command-rate ratio is .4192 [.4148, .4230], meeting its criterion. Tracking's upper interval .0272 m is below the +.03 m margin on these reused draws. Consequently the three-criterion matched requirement is not met. Fixed probing and removal of health-dependent allocation confound the B–E effort attribution; no probe-only ablation identifies the cost. Healthy B/C scientific records are exactly equal, consistent with no health/probe divergence before a latch.

Instrumented host timing also limits deployment claims. D has 41 observed 10 ms deadline misses in 7/60 runs, E 104 in 20/60; maxima are 282.211 and 196.825 ms. Every D/E per-run P99 is below 10 ms (largest 4.515/7.749 ms), but zero-overrun feasibility fails. Mean per-call times averaged across runs are .531/.796 ms. E's largest logical history footprint is 267,494 bytes, below 2 MiB; D's is 5,892 bytes. E performs 21,684 replay calls, with largest recorded replay time 23.949 ms. Timing includes diagnostic footprint measurement and shared host load, as specified in the protocol; it is not a target-processor worst-case execution bound.

The justified next research claim is narrower than a replacement controller: navigation and timestamp handling address the predicted mechanisms on these development histories, while identification under actuator uncertainty, matched effort, blackout peaks and deadline overruns remain unresolved. No parameter selection or further experiment follows from this exploratory report.
