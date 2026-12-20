# Independent statistical verification of fault diagnosis

The nuisance projection removes the strong-actuator healthy alarms in these ten fresh draws, but does not establish reliable isolation. It replaces ten actuator false alarms before fault onset with four correct and six wrong post-onset isolations, leaves four combined healthy alarms, and introduces one wrong isolation on the matched plant. The comparison supports a useful healthy-model direction for further work; it does not qualify this fixed-threshold comparator as a replacement.

## Record verification

The independent, standard-library analysis is [stage_d_detector_analysis.py](../../experiments/stage_d/stage_d_detector_analysis.py). Run `python3 experiments/stage_d/stage_d_detector_analysis.py` from the repository root. It reads only the actuator and effort/timing run exports and their decision CSVs. It launches no simulation and reads no reserved or confirmation results.

All scheduled inputs are present, unique, and completed:

| Cohort | Simulation files | Detector/run records | Decision rows checked |
|---|---:|---:|---:|
| Recovered effort/probe, seeds 8501–8506 | 180 | 180 | No decision traces retained |
| Mechanism, seeds 8501–8506 | 234 | 234 | 88,218 |
| Fresh monitoring-only comparison, seeds 740101–740110 | 60 | 120 | 45,240 |

The 234 mechanism cases comprise 168 primary cases, 48 amplitude cases and 18 offline truth controls. Each fresh simulation supplies one Frozen and one Nuisance record on the same measured-command E trajectory, at a fixed 20 N probe. There are zero configuration failures in either cohort. Every saved decision trace contains 377 decisions, from 2.4 through 40.0 s at 0.1 s spacing.

For every mechanism and fresh decision, the verification independently reconstructs the winning score, runner-up gap, qualification, consecutive-win count and first permanent latch from the eight exported scores/losses and minimum singular value. The gates are score ≥.15, gap ≥.07, fitted loss ≥.23, nominal minimum singular value ≥.23, and three consecutive qualifying wins. It then reconstructs healthy alarms, false alarms before fault onset, correct T2 and wrong post-onset isolations, no-latch misses, unresolved candidates and conditional delay from the first latch, with onset fixed at 15 s. Every recorded result agrees. The .7 column-RMS mask, .03 ridge, .14 s filter and 2.4 s centering window are confirmed in source; intermediate vectors needed to recompute those operations are not retained in the decision exports.

Every field intended to be shared by the two fresh detectors is exactly equal as a CSV string, including tracking, effort, navigation consistency, timing and nominal excitation metrics. The entire paired differences for these fields are therefore zero. This follows the monitoring-only design: the nuisance result is scored offline against the same trajectory and does not feed allocation. It is not evidence about the tracking of a closed-loop implementation using its health estimates.

The recovered consolidated exports match every original run field. Independently recalculated means, maxima, worst-seed identities and finite sample counts agree with all 522 probe and 1,549 mechanism metric cells; event counts and Wilson bounds agree with all 84 probe and 102 mechanism event cells.

## Fresh outcomes and uncertainty

Each entry below uses ten draws within its profile. Pre-onset, correct post-onset, wrong post-onset and no-latch miss are mutually exclusive and sum to ten for each faulted cell. A false alarm before fault onset remains a failed isolation even if its location happens to be T2.

| Profile | Detector | Healthy alarms | Fault pre-onset | Correct post-onset | Wrong post-onset | No-latch miss |
|---|---|---:|---:|---:|---:|---:|
| Matched | Frozen | 0/10 | 0/10 | 10/10 | 0/10 | 0/10 |
| Matched | Nuisance | 0/10 | 0/10 | 9/10 | 1/10 | 0/10 |
| Actuator | Frozen | 10/10 | 10/10 | 0/10 | 0/10 | 0/10 |
| Actuator | Nuisance | 0/10 | 0/10 | 4/10 | 6/10 | 0/10 |
| Combined | Frozen | 10/10 | 10/10 | 0/10 | 0/10 | 0/10 |
| Combined | Nuisance | 4/10 | 4/10 | 1/10 | 5/10 | 0/10 |

The matched regression is seed 740106: Frozen first isolates T2 at 15.9 s, while Nuisance first isolates T4 at 16.6 s. The nuisance combined healthy alarms occur at seeds 740101, 740106, 740107 and 740109, respectively at 11.3, 9.3, 10.0 and 7.7 s; those same draws also latch before onset in their faulted counterparts.

The per-cell event probabilities use two-sided Wilson 95% intervals. With ten trials, the intervals for counts used above are:

| Events / 10 | Estimated probability | Wilson 95% interval |
|---:|---:|---:|
| 0 | .00 | [.000, .278] |
| 1 | .10 | [.018, .404] |
| 4 | .40 | [.168, .687] |
| 5 | .50 | [.237, .763] |
| 6 | .60 | [.313, .832] |
| 9 | .90 | [.596, .982] |
| 10 | 1.00 | [.722, 1.000] |

The following contrasts use Nuisance minus Frozen within each seed. They resample the ten paired seed differences with replacement, using 20,000 replicates, Python random seed 18042026, and the 500th and 19,500th sorted bootstrap means. Intervals are exploratory percentile 95% intervals with no multiplicity adjustment.

| Profile and event | Mean probability change | Paired bootstrap 95% interval |
|---|---:|---:|
| Matched correct isolation | −.10 | [−.30, .00] |
| Matched wrong isolation | +.10 | [.00, +.30] |
| Actuator healthy alarm | −1.00 | [−1.00, −1.00] |
| Actuator false alarm before fault onset | −1.00 | [−1.00, −1.00] |
| Actuator correct isolation | +.40 | [+.10, +.70] |
| Actuator wrong isolation | +.60 | [+.30, +.90] |
| Combined healthy alarm | −.60 | [−.90, −.30] |
| Combined false alarm before fault onset | −.60 | [−.90, −.30] |
| Combined correct isolation | +.10 | [.00, +.30] |
| Combined wrong isolation | +.50 | [+.20, +.80] |

A degenerate paired bootstrap interval means every observed seed had the same difference. It does not establish a population probability of zero or one; the Wilson intervals retain the uncertainty from ten draws. Healthy and faulted instances share their history before 15 s, and the same draws are reused across profiles. These cells must not be pooled as independent trials. The 377 overlapping decisions per run are not 377 independent trials either. Existing six-seed cells likewise have Wilson bounds [0,.390] for 0/6 and [.610,1] for 6/6.

## Delay conditional on correct first isolation

| Profile | Frozen correct cases and mean delay | Nuisance correct cases and mean delay |
|---|---|---|
| Matched | 10/10; 2.080 s | 9/10; 2.300 s |
| Actuator | 0/10; undefined | 4/10; 1.975 s |
| Combined | 0/10; undefined | 1/10; 1.900 s |

For the nine matched draws where both first isolations are correct, the paired delay increase is .0889 s with bootstrap 95% interval [.0000,.2667] s. There are no finite paired correct-delay comparisons for Actuator or Combined because Frozen never correctly isolates there. Neither a mean over only successful cases nor a singleton delay represents detection performance on all draws. The −1 no-latch sentinel is never averaged into a time statistic.

## Tracking, consistency and worst cases

These means are identical for both fresh detectors. Tracking is position RMSE over 15–40 s; this is only a scoring boundary for healthy cases. Normalized NEES is the per-run mean divided by the E navigation dimension, 15. DVL/USBL NIS are unnormalized three-dimensional statistics, and depth NIS is one-dimensional.

| Profile | Fault | Tracking mean / worst (m) | Normalized NEES | NEES 95% coverage | DVL / depth / USBL mean NIS |
|---|---:|---:|---:|---:|---:|
| Matched | 0 | .04991 / .06769 | 1.0023 | .9495 | 3.0183 / 1.0001 / 3.0096 |
| Matched | 1 | .06657 / .09293 | 1.0109 | .9500 | 3.0186 / .9995 / 3.0575 |
| Actuator | 0 | .07254 / .10349 | .9883 | .9514 | 3.0186 / 1.0002 / 3.0107 |
| Actuator | 1 | .11527 / .16442 | 1.0049 | .9526 | 3.0187 / .9993 / 3.0587 |
| Combined | 0 | .07663 / .11667 | .9915 | .9451 | 3.0240 / .9965 / 3.0794 |
| Combined | 1 | .10693 / .14405 | 1.0016 | .9448 | 3.0245 / .9954 / 3.1149 |

Across fresh cases, the worst post-boundary tracking is .164416 m at seed 740102, faulted Actuator. The largest whole-run position deviation is .298898 m at seed 740105, Combined, in both healthy and faulted instances. The largest normalized NEES is 1.42807 at seed 740108, healthy Matched; the six cell means range .9883–1.0109. Per-cell mean DVL/depth/USBL 95% NIS coverages range .9494–.9501 / .9429–.9485 / .9563–.9617. These descriptive checks support the E navigation consistency observed in these draws; they do not prove independence or a calibrated fault-score likelihood.

The older mechanism cohort contains substantially worse C navigation cases. Its largest tracking RMSE is .482555 m and maximum deviation .735992 m, both faulted Compound C seed 8502. Its largest normalized NEES is 181.1457 at faulted Combined C seed 8506; largest DVL NIS is 12.4885 at faulted Compound C seed 8506. These cases remain in the raw and summary exports. A fresh E-only comparison cannot be used to characterize C consistency.

Per-tick physical errors, estimator covariances, innovations, commands and plant trajectories are not saved in these experiment folders. Consequently this verification independently verifies the exported per-run NEES/NIS and tracking aggregation, their pair equality and worst-case selection; it cannot independently reconstruct their underlying quadratic forms or time integrations. The probe command/produced null-space plus wrench-bearing effort identities do hold in all 180 exported rows to relative tolerance 1e−9.

## Recorded results and analysis sources

Machine-readable outputs are [detector_runs.csv](../../results/stage_d/detector_runs.csv), [detector_summary.csv](../../results/stage_d/detector_summary.csv), [detector_events.csv](../../results/stage_d/detector_events.csv), [detector_pairs.csv](../../results/stage_d/detector_pairs.csv), and [detector_audit.json](../../results/stage_d/detector_audit.json). The summary retains each metric's finite denominator, minimum, maximum and worst seed, and the paired file lists the actual contributing seeds.

Projection changes the score distribution while retaining the historical gates. This experiment supplies empirical outcomes for that restricted, uncalibrated comparator, and supplies no false-alarm or isolation guarantee outside these conditions.
