# Acquisition-time replay timing

The frozen estimator met the per-run P99 budget on every serial tape. All 24 warmed frozen runs also met the 10 ms epoch deadline. The three cold frozen runs missed the deadline 19 times. The hard deadline remains open, and target-processor latency is unmeasured.

## Measurement

The inputs were 12 packet tapes from replay configuration E with fixed allocation policy from six development seeds, 8501–8506, in Matched and Transport. Each tape preserves 4,001 consecutive 10 ms IMU epochs and their delivered aiding envelopes. E uses a 0.70 s history. The measurements used MATLAB R2025b with `-singleCompThread` on an AMD Ryzen 7 7435HS, Ubuntu 22.04.5. Other MATLAB simulations paused during measurement. The host was shared with the operating system, and scheduler time was not measured separately. Input tapes (research archive) · [Measurement harness](../../experiments/effort_timing/effort_timing_profile.m)

The reference method uses the replay source from the numerical reference implementation under the temporary function name `stage_c_replay_frozen`. The estimator timer covers replay and the controller state adapter, as in the navigation comparison. Host launch, tape loading, filter initialization and the profiling script's output logging have separate timers. The `lean` method skips the per-epoch logical size lookup. The historical `fast` trial also skipped the admission and history loop on empty arrivals. The `profile` method retains the size lookup and adds timers within replay. [Replay source](../../src/navigation/stage_c_replay.m) · [Historical trial patch](../../results/effort_timing/timing/historical_fast_trial.patch)

Cold runs used a fresh process for each frozen and fast replay on Transport seeds 8501–8503, with the method order reversed on seed 8502. The serial warm process first replayed a complete Transport tape with each of these two methods. It then ran an untimed frozen reference on each tape, followed by two timed repetitions per method, alternating forward and reverse method order. The warm checks compared the state, covariance, controller adapter output, event innovations and event counters exactly at every epoch. [Per-run timings](../../results/effort_timing/timing/timing_summary.csv) · Serial console log (research archive)

## Deadlines

P99 is the empirical nearest rank within each run. The table averages those P99 values and retains the largest observed P99 and epoch time. Misses count epochs above 10 ms, including tick zero. The pre-specified engineering criteria require P99 below 10 ms per run, zero epoch misses and at most 2 MiB of logical history. [Mode summaries](../../results/effort_timing/timing/timing_mode_summary.csv) · [Navigation comparison protocol](../protocols/stage_c_protocol.md)

| Condition | Profile | Method | Runs | Mean of run P99s (ms) | Largest P99 (ms) | Max epoch (ms) | Misses |
|---|---|---|---:|---:|---:|---:|---:|
| Cold | Transport | Frozen | 3 | 4.935 | 5.085 | 29.468 | 19 |
| Cold | Transport | Fast | 3 | 4.824 | 4.870 | 30.638 | 15 |
| Warm | Matched | Frozen | 12 | 0.684 | 0.826 | 6.946 | 0 |
| Warm | Matched | Lean | 12 | 0.539 | 0.644 | 1.719 | 0 |
| Warm | Matched | Fast | 12 | 0.546 | 0.663 | 11.072 | 1 |
| Warm | Matched | Profile | 12 | 0.691 | 0.745 | 13.060 | 1 |
| Warm | Transport | Frozen | 12 | 4.327 | 4.546 | 7.654 | 0 |
| Warm | Transport | Lean | 12 | 4.192 | 4.504 | 7.547 | 0 |
| Warm | Transport | Fast | 12 | 4.179 | 4.395 | 5.858 | 0 |
| Warm | Transport | Profile | 12 | 4.401 | 4.669 | 8.575 | 0 |

Host launch to the batch entry point took 5.50–9.42 s, tape load took 123–140 ms, and filter setup took 69–86 ms. These intervals precede the first estimator call. The frozen first epoch took 28.67–29.47 ms with zero replay and missed the deadline on all three cold runs. Sixteen cold frozen misses occurred after tick zero. Across both cold methods, 20 of 34 misses had zero replay, and all 34 fell within the first 0.27 s of tape time. The seven cold frozen misses with replay recomputed 8 or 12 epochs, and the longest replay section was 9.883 ms. Both warm misses occurred at tick zero on the first Matched tape. [All 36 observed overruns](../../results/effort_timing/timing/timing_overruns.csv)

The largest instrumented logical buffer was 267,494 bytes, approximately 261.2 KiB. This satisfies the 2 MiB budget on the measured histories. For methods with the per-epoch lookup disabled, the summary records the end-of-tape logical size measured outside the timer. The logical size includes the replay context but excludes process-wide and transient allocations. [Per-run timings](../../results/effort_timing/timing/timing_summary.csv)

## Where the time goes

The sectional means below use only the `profile` runs. The history column includes traversal and writes after subtracting timed propagation, aiding updates and event logging. Event logging within replay averaged 0–0.013 ms across the groups. The measurement script's output logging after the estimator timer averaged 0.005–0.008 ms. [Section detail](../../results/effort_timing/timing/timing_sections.csv)

| Profile | Replayed steps | Epochs | Estimator (ms) | Validation and ring (ms) | Admission (ms) | Propagation (ms) | Update (ms) | History (ms) | `whos` (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Matched | 0 | 48,012 | 0.329 | 0.038 | 0.030 | 0.066 | 0.023 | 0.021 | 0.101 |
| Transport | 0 | 33,930 | 0.287 | 0.042 | 0.016 | 0.063 | 0.000 | 0.020 | 0.102 |
| Transport | 1–12 observed | 13,436 | 1.030 | 0.042 | 0.071 | 0.590 | 0.092 | 0.061 | 0.111 |
| Transport | 60 | 646 | 4.662 | 0.038 | 0.068 | 3.031 | 1.018 | 0.266 | 0.140 |

The 60-step USBL deliveries occupied 1.35% of the profiled Transport epochs. Propagation and previous aiding updates accounted for about 87% of the mean estimator time at those deliveries. The 0.60 s USBL delay creates this workload even with a warmed process. In the navigation study, long replay also concentrated lateness under concurrent host load. The present cold results show a separate source of deadline misses before the first long replay. [Transport delay settings](../../src/configuration/mismatch_spec.m) · [Inertial navigation and replay results](stage_c_report.md#tracking-cost-and-feasibility)

Turning off the `whos` lookup reduced paired warm mean times by 0.103 ms in both profiles, or 34% in Matched and 20% in Transport. It reduced warm Transport P99 by 0.136 ms on average and improved P99 in 10 of 12 repeats. The empty-arrival trial saved a further 0.018 ms in Matched and 0.021 ms in Transport on means. Its incremental P99 change was +0.008 ms in Matched and −0.013 ms in Transport, with one added warm miss. The fewer cold misses in that trial came with a higher maximum cold epoch time. [Paired timing changes](../../results/effort_timing/timing/timing_pairs.csv)

The delivered replay code keeps the default byte lookup and the original computation. It offers `lean` for explicit timing measurements with the lookup disabled and `profile` for sectional accounting. The empty-arrival branch was removed because it provided no consistent tail improvement. The raw evidence and historical trial patch remain available for reproducing that comparison. [Replay source](../../src/navigation/stage_c_replay.m) · [Historical trial patch](../../results/effort_timing/timing/historical_fast_trial.patch)

## Verification and records

The final replay passed 13 navigation validation groups. The default, lean and profiled modes reproduced archived state, covariance, complete context and event diagnostics at three history bounds, apart from the expected timing and footprint fields. The default simulation also reproduced the archived non-timing histories in all five arms, and the causal probe taper passed. The legacy suite passed 30 groups. Navigation and effort validation (research archive) · Legacy regression (research archive)

The 102 raw files match `cold_*.csv.gz` and `serial_*.csv.gz` under `results/effort_timing/timing`. The losslessly compressed files preserve all 408,102 epochs. The SHA-256 inventory covers their uncompressed bytes. Per-run summaries and aggregate tables are plain CSVs. Reproduction of the historical trial uses the patch and archived replay source in a separate working copy with the captured tapes to preserve these measurements. [Raw files and tables](../../results/effort_timing/timing) · [Raw SHA-256 inventory](../reproducibility.md)
