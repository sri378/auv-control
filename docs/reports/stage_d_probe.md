# Probe amplitude, thrust effort and diagnostic information

Reducing the fixed probe from 20 to 12 N removes most of the matched excess thrust cost and retains matched isolation on these six development draws. It also introduces one wrong isolation under transport mismatch. Removing the probe saves more effort but produces four matched misses and two transport misses. All three amplitudes retain the healthy-actuator false alarms and actuator false alarms before fault onset. These data support an effort/information tradeoff and further diagnostic work, not a generally qualified replacement policy.

The source is the 180 completed, unique seed/profile/policy rows in [results/effort_timing/runs](../../results/effort_timing/runs), reconciled in [probe_runs.csv](../../results/stage_d/probe_runs.csv). D1 uses 90 rows: seeds 8501–8506 × five profiles × Fixed20/Fixed12/Fixed0. The other 90 recovered LatchTaper/Effort20/Effort12 rows remain available as ancillary, previously authorized experiments; they do not enter this recommendation or the D1 matched-criteria calculation. No new simulation or reserved/confirmation data are used here.

All three D1 policies use acquisition-time replay navigation, unit-health allocation and monitoring-only fault diagnosis, with the same controller and allocator objective; their fixed probe amplitude changes. Thus an incorrect label cannot itself alter allocation in this experiment. Seeds, rather than time samples or profiles, are the paired resampling unit. Intervals below come from the coordinator's [analysis script](../../experiments/stage_d/stage_d_analysis.py): 6,000 whole-seed bootstrap resamples, fixed random seed 4975757, percentile 95% intervals. These are exploratory, unadjusted intervals on six reused draws. HealthyActuator and Actuator share their pre-fault histories and cannot be pooled into twelve independent false-alarm trials. Archived navigation-comparison data enter only the matched criteria below.

## Cost and tracking

Entries show the six-seed means in Fixed20 / Fixed12 / Fixed0 order. Squared produced thrust is a force-effort proxy, not electrical energy. Tracking is position RMSE over 15–40 s, a scoring boundary rather than a fault onset for the healthy profiles.

| Profile | Squared produced thrust (N²·s) | RMS command rate (N/s) | Tracking (m) |
|---|---:|---:|---:|
| Healthy | 78,743 / 49,849 / 33,595 | 76.89 / 56.12 / 39.92 | .05962 / .05962 / .05962 |
| Matched fault | 79,713 / 52,275 / 36,787 | 77.37 / 56.54 / 40.28 | .07989 / .07983 / .07978 |
| HealthyActuator | 40,218 / 32,807 / 28,222 | 77.74 / 57.36 / 41.55 | .08281 / .08696 / .09084 |
| Actuator fault | 41,807 / 34,384 / 29,837 | 78.08 / 57.83 / 42.15 | .12418 / .12681 / .12975 |
| Transport fault | 79,718 / 52,375 / 37,015 | 79.97 / 60.04 / 45.11 | .08567 / .08564 / .08561 |

Paired changes against Fixed20 establish that cost savings persist across all five profiles. Tracking changes remain tiny under the matched and transport plant, but lower excitation modestly worsens tracking under actuator mismatch.

| Profile | Fixed12 − Fixed20 thrust effort, 95% CI (N²·s) | Fixed0 − Fixed20 thrust effort, 95% CI (N²·s) | Fixed12 − Fixed20 tracking, 95% CI (m) |
|---|---:|---:|---:|
| Healthy | −28,894 [−28,910, −28,878] | −45,149 [−45,172, −45,124] | −.0000005 [−.0000011, approximately 0] |
| Matched fault | −27,438 [−27,497, −27,370] | −42,927 [−43,071, −42,757] | −.000053 [−.000071, −.000036] |
| HealthyActuator | −7,411 [−7,597, −7,275] | −11,996 [−12,267, −11,776] | +.00415 [+.00303, +.00530] |
| Actuator fault | −7,423 [−7,593, −7,295] | −11,970 [−12,206, −11,713] | +.00263 [+.00078, +.00443] |
| Transport fault | −27,343 [−27,418, −27,280] | −42,703 [−42,886, −42,551] | −.000037 [−.000075, +.000005] |

At matched fault, command-null effort falls 52,041 → 18,737 → 1.34 N²·s; produced-null effort falls 44,232 → 17,946 → 3,132 N²·s. The orthogonal decomposition uses `null(B)` and satisfies produced-null plus produced-wrench-bearing effort equals total produced effort. The Fixed12 matched saving is 26,286 N²·s [26,238, 26,324] in produced-null effort, about 96% of the total saving. Produced-wrench-bearing effort changes 35,481 → 34,329 → 33,655 N²·s. Command-null thrust need not remain null after channel-dependent dynamics or loss; neither null projection nor the effort integral alone measures its effect on the vehicle. On the healthy matched plant the wrench-bearing effort is nearly unchanged at 33,594 N²·s, making the direct excitation cost particularly clear.

The actuator profile behaves differently: lower probing reduces effort while worsening achieved force/moment residuals. Fixed20/12/0 achieved-force RMS is 52.02/55.30/58.70 N and achieved-moment RMS 20.95/22.29/23.41 N·m; normalized wrench RMSE is .613/.661/.706. Fixed12 − Fixed20 force residual is +3.28 N [3.16, 3.39], and tracking worsens +.00263 m. This is a closed-loop amplitude contrast: reduced produced force and changed physical response must be considered alongside reduced thrust cost. It is not an electrical efficiency measurement.

## Identification and safety events

| Profile | Fixed20 | Fixed12 | Fixed0 |
|---|---|---|---|
| Healthy | 0/6 healthy alarms | 0/6 healthy alarms | 0/6 healthy alarms |
| Matched fault | 6/6 correct | 6/6 correct | 2/6 correct; 4/6 missed |
| HealthyActuator | 6/6 healthy alarms | 6/6 healthy alarms | 6/6 healthy alarms |
| Actuator fault | 6/6 false alarms before fault onset | 6/6 false alarms before fault onset | 6/6 false alarms before fault onset |
| Transport fault | 6/6 correct | 5/6 correct; 1/6 wrong | 4/6 correct; 2/6 missed |

The wrong Fixed12 transport isolation is seed 8501: T1 at 15.5 s instead of the injected T2. Matched Fixed20 and Fixed12 have the same mean correct conditional delay, 2.05 s, with paired difference 0.00 s [−.05, +.05]. Fixed0 correctly isolates only seeds 8504 and 8505, at delays 4.9 and 7.8 s. Transport correct conditional delays are 2.02 s on six Fixed20 cases, 2.26 s on five Fixed12 cases and 10.85 s on four Fixed0 cases. These denominators differ; the exported delay contrasts use only pairs with finite correct delays and cannot describe the missed or wrong cases. A mean of `FirstLatch_s` would mix the −1 missing-latch sentinel into seconds and is not used.

The fraction of eligible IMU epochs satisfying the nominal minimum-singular-value threshold is 80.2/79.4/5.6% at matched fault and 82.2/81.7/7.3% under transport. Removing probing therefore removes much of the useful nominal excitation. In HealthyActuator, that fraction drops 97.5/97.8/12.9%, while all six runs still alarm. Mean minimum singular values there are .440/.448/.167. The rank statistic concerns the assumed single-loss dictionary; its favorable value does not exclude a healthy actuator with different dynamics. Even a low whole-run eligible fraction can contain enough early qualifying windows to trigger the permanent latch. Fixed20/12/0 mean false alarm times before fault onset on Actuator are 2.617/2.667/2.633 s, far before the 15 s fault. Faulted and healthy actuator rows have matching early latch locations for each policy. The probe changes candidate locations at 0 N without restoring attribution.

With six independent seed draws, 0/6 events still has a Wilson 95% upper bound of .390, and 6/6 has a lower bound of .610. The complete outcomes and Wilson intervals are in [probe_events.csv](../../results/stage_d/probe_events.csv); these small cells do not establish population-level equivalence or safety.

## Matched tracking and actuator-effort criteria

The corresponding archived navigation comparison pairs each matched D1 row with the same-seed StageAGuarded reference row (configuration B) in `results/stage_c/development`. The [protocol](../protocols/stage_c_protocol.md) requires the upper paired 95% limit of tracking E−B to stay below +.03 m and each effort/rate ratio below 1.20. These are architecture-plus-probe comparisons to B, unlike the probe-only contrasts above.

| Policy | Tracking difference mean [95% CI], m | Produced-thrust ratio mean [95% CI] | Command-rate ratio mean [95% CI] | All three criteria |
|---|---:|---:|---:|---|
| Fixed20 | +.00322 [−.03656, +.02714] | 1.2147 [1.1870, 1.2444] | .4192 [.4148, .4230] | Fail effort |
| Fixed12 | +.00317 [−.03661, +.02707] | .7964 [.7816, .8121] | .3063 [.3006, .3108] | Pass |
| Fixed0 | +.00312 [−.03665, +.02700] | .5602 [.5511, .5699] | .2182 [.2098, .2243] | Pass |

Ratios are means of six within-seed ratios, not ratios of subgroup means. Passing these matched criteria does not incorporate isolation correctness. Fixed0 demonstrates that distinction directly: the criteria are met despite four matched misses. Fixed12 is a useful candidate amplitude for subsequent research because it retains matched diagnosis at much lower effort, but its transport error and unchanged healthy-actuator false alarms prevent a broad replacement claim. No new thresholds, allocator weight or confirmation selection is justified by this report.
