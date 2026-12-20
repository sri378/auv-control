# Post-holdout sensitivity analysis

The study examines two limitations of the completed inspection-AUV simulation. It varies actual sensor white noise while retaining the original filter assumptions, then sweeps controlled USBL delivery delay across the 700 ms history boundary. The final architecture and the holdout data and conclusions remain fixed. [Protocol](../protocols/sensitivity_manifest.md) · [Original holdout](holdout_report.md)

## Design and implementation

The Healthy trajectory, physical plant, nominal allocation, zero probe, fault detector and bounded integral controller are held fixed. The 20 new seeds are reused across all 17 configurations. A has three replay configurations (60 jobs); B compares arrival and replay at seven delays (280 jobs). The analysis resamples matched whole seeds within each contrast and reports exploratory percentile intervals from 50,000 resamples. Estimates below refer to this single simulated trajectory and the specified conditions.

For A, the actual accelerometer, gyroscope, DVL, depth and USBL white-noise standard deviations are scaled together. The corresponding variances scale by 0.25, 1 and 4. Initial bias and its random walk, initial state distribution, filter covariance assumptions and sensor rates are unchanged. This changes the measurements reaching both navigation and the control feedback adapter. The direction of the tracking response is an empirical closed-loop result.

The separate driver is generated from the evaluated simulator by guarded exact substitutions. It uses plant-side calibration for drawing the measurements, and nominal calibration for the covariance carried by the transport envelopes. It allows the frozen integral controller to run with either B navigation mode and records admission counts outside the timer. ESKF parameters still come from the nominal controller configuration. The estimator receives timestamped sensor values with their nominal covariances. No oracle or truth-based feedback is enabled. The public shortened smoke run matched the production simulator exactly after removing timing fields and the new admission counters. [Driver](../../experiments/sensitivity/sensitivity_driver.m) · Public test (research archive)

In B, the only transport change is USBL delay. DVL and depth have zero added delay and no extra losses. The original Transport profile delayed multiple sensors and added losses. Aiding queued beyond the end of the 40 s mission is not flushed and is reported separately from age rejection.

## Noise misspecification

With nominal white noise, mean normalized NEES was 1.032 and the central 95% interval contained 95.5% of the per-run navigation epochs on average. The nominal configuration matched the B zero-delay histories for every seed. At half noise, the estimator was conservative on average, with NEES 0.545 and only 66.8% central coverage because many values fell below the nominal lower bound. At twice the noise, mean NEES reached 2.993 and central coverage fell to 14.5%. The raw NIS values show why using the correct assumed noise matters. The two three-dimensional aiding sensors had nominal means near three, while depth was near one. Doubling the actual standard deviations moved all three NIS means to about four times nominal.

Mean tracking RMSE increased from 0.073 to 0.120 m under doubled noise. The worst post-15 s tracking RMSE in A was 0.174 m, below the previously used 0.20 m descriptive mission flag. This indicates that tracking remained below that flag for these runs even while covariance consistency deteriorated. It does not establish a universal operating tolerance for sensor-noise mistakes.

## Delay and the age boundary

The integer clock confirmed the configured age at delivery. At 700 ms the acquisition is exactly the oldest admissible epoch in a 71-slot window. Replay recomputed up to 70 navigation steps and retained all delivered USBL observations, just as the arrival arm admitted them. The distinction is when the observation is fused. At 700 ms, mean full-run tracking RMSE was 0.080 m with acquisition-time replay and 0.320 m with arrival-time fusion.

At 800 ms and above, both navigation modes discarded every delivered USBL packet through their shared admission gate. All six beyond-window configurations produced exactly the same scientific history per seed. Mean estimation RMS was 0.261 m and tracking RMSE was 0.263 m. The 700 ms arrival arm tracked even worse in this comparison because it fused substantially stale absolute positions as though current. The beyond-window normalized NEES returned much closer to one while absolute error was high. A covariance consistency score near one cannot establish that navigation is still accurate or that the remaining sensors supply an absolute position fix.

Epoch-zero and the endpoint are both represented in the counts. At zero delay, all 81 USBL measurements arrive and are admitted. Positive delays leave one to three acquisitions queued when the simulation ends. DVL and depth remained available throughout. Above 700 ms, USBL NIS and coverage are undefined because no USBL innovations are accepted.

## Absolute and paired results

All 340 expected IDs were reconciled with one result per ID. No jobs failed or were missing. Position-estimation RMS uses 100 Hz navigation epochs. Tracking RMSE and maximum trajectory deviation use the 200 Hz plant ticks. Coverage is a within-run temporal fraction, summarized across seeds. [All absolute metrics and extrema](../../results/sensitivity/absolute.csv) · [Paired observations](../../results/sensitivity/paired_differences.csv) · [All paired intervals](../../results/sensitivity/paired_summary.csv)

| Actual SD | Estimation RMS (m) | Tracking RMSE (m) | 15–40 s tracking RMSE (m) | Normalized NEES | Central NEES coverage | DVL / depth / USBL NIS |
|---|---:|---:|---:|---:|---:|---:|
| 0.5× | .0379 | .0552 | .0337 | .5451 | .6684 | .777 / .257 / .775 |
| 1.0× | .0598 | .0727 | .0548 | 1.0318 | .9549 | 3.012 / 1.015 / 2.942 |
| 2.0× | .1117 | .1201 | .1035 | 2.9933 | .1446 | 11.953 / 4.049 / 11.627 |

| Paired change from 1.0× | Estimation RMS (m), mean [95% CI] | Tracking RMSE (m), mean [95% CI] | Normalized NEES, mean [95% CI] |
|---|---:|---:|---:|
| 0.5× | −.0218 [−.0246, −.0193] | −.0175 [−.0206, −.0147] | −.4867 [−.5241, −.4518] |
| 2.0× | +.0519 [+.0479, +.0563] | +.0474 [+.0426, +.0527] | +1.9615 [+1.8171, +2.1212] |

The maximum instantaneous estimation errors across the 20 seeds were 0.171, 0.227 and 0.415 m at 0.5×, 1.0× and 2.0×. Maximum instantaneous tracking deviations were 0.437 m in all three at three-decimal precision. Under doubled noise, central NIS coverage was 49.1% for DVL, 71.5% for depth and 49.1% for USBL. Nominal values were 95.3%, 95.0% and 95.2%. [Noise figure](../../figures/sensitivity/noise_sensitivity.pdf)

The slash-separated scientific and P99 columns give arrival / replay means. USBL counts are delivered / accepted / too old / still queued at mission end. They were identical between arms at every delay.

| USBL age (ms) | USBL counts per run | Estimation RMS (m) | Tracking RMSE (m) | Normalized NEES | Mean P99 (ms) | Max replay steps |
|---:|---:|---:|---:|---:|---:|---:|
| 0 | 81/81/0/0 | .0598 / .0598 | .0727 / .0727 | 1.032 / 1.032 | .754 / .861 | 0 |
| 300 | 80/80/0/1 | .1450 / .0636 | .1430 / .0759 | 2.942 / 1.033 | .735 / 3.119 | 30 |
| 600 | 79/79/0/2 | .2825 / .0674 | .2742 / .0793 | 9.197 / 1.033 | .737 / 5.266 | 60 |
| 700 | 79/79/0/2 | .3302 / .0686 | .3204 / .0804 | 12.273 / 1.033 | .728 / 5.951 | 70 |
| 800 | 79/0/79/2 | .2614 / .2614 | .2630 / .2630 | 1.078 / 1.078 | .687 / .830 | 0 |
| 1000 | 79/0/79/2 | .2614 / .2614 | .2630 / .2630 | 1.078 / 1.078 | .667 / .797 | 0 |
| 1500 | 78/0/78/3 | .2614 / .2614 | .2630 / .2630 | 1.078 / 1.078 | .681 / .807 | 0 |

| Age (ms) | Replay − arrival estimation RMS (m), mean [95% CI] | Replay − arrival tracking RMSE (m), mean [95% CI] |
|---:|---:|---:|
| 0 | 0 [0, 0] | 0 [0, 0] |
| 300 | −.0814 [−.0922, −.0697] | −.0671 [−.0788, −.0548] |
| 600 | −.2151 [−.2266, −.2025] | −.1950 [−.2076, −.1815] |
| 700 | −.2617 [−.2733, −.2491] | −.2400 [−.2529, −.2264] |
| 800, 1000, 1500 (each) | 0 [0, 0] | 0 [0, 0] |

Replay's largest instantaneous tracking deviation in the beyond-window cases was 0.642 m, shared with arrival. In B, 124 of 280 runs exceeded 0.20 m post-15 s RMSE. This included all arrival runs at 600 and 700 ms and 14 of 20 seeds per arm at each larger delay. None of the replay runs up to and including 700 ms exceeded the flag. [Delay figure](../../figures/sensitivity/delay_sensitivity.pdf) · [Per-condition status](../../results/sensitivity/condition_status.csv)

## Timing and provenance

All per-run navigation P99 values were below 10 ms. The worst was 6.289 ms at 700 ms replay. The arrival context used 5,892 logical bytes. Replay used 264,994–267,494 logical bytes. This is context accounting, excluding process memory and the transport queue. The delayed replay cost increased through 700 ms and fell once the filter rejected the old observations. The timer starts around the frozen navigation call, excluding process startup, prior construction and transport. Parallel desktop scheduling and run order can affect timing.

All 25 measured navigation overruns are retained. One sample, 117,109.96 ms at 23.51 s in `A_168420011_sd200`, spanned an external process suspension. The recorded sample is retained. The 24 overruns outside the pause reached at most 85.772 ms, at epoch zero. No B job reported an overrun on this host. Four mission wall times include the same suspension. These measurements do not establish a deadline guarantee. [Overrun epochs](../../results/sensitivity/navigation_overruns.csv)

The sensitivity analysis uses the saved individual records. [Reproduction instructions](../reproducibility.md) · [Saved outcomes](../../results/sensitivity/runs.csv)

Covariance calibration depends strongly on actual noise. Replay can recover substantial navigation and tracking accuracy for the tested observations inside its age window. Absolute position tracking degrades when USBL consistently exceeds that window. These results describe the evaluated simulator and fixed study settings. No parameters or operating policies were changed afterward.
