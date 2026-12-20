# Independent engineering verification of the fault-tolerant AUV comparison

30 November 2026 · MATLAB R2025b Update 4 · simulation portfolio assessment

The primary tracking result reproduces. Adaptive allocation reduced post-fault position RMSE in all 20 matched seeds, by an average of **0.03878 m (28.89%)**, with **17.8% more squared produced thrust**. The controller, EKF and observer used causal measurements and command history. The evidence supports a benefit for the specified trajectory, fault and sensor outage. Other faults and new disturbances produced counterexamples.

## Findings by severity

| Severity | Finding | Action |
|---|---|---|
| Critical | None found in the evaluated plant, control loop, data flow or benchmark calculations. | No corrective redesign indicated for this portfolio. |
| Major engineering limitation | The EKF becomes severely overconfident during degradation. On the demonstration, supplying the realized wrench to the EKF in a diagnostic run reduced standard-case mean NEES from 258.68 to 16.60. | Keep the fault-period uncertainty limitation next to any navigation-accuracy claim. A future fault-aware EKF would need to propagate uncertainty in estimated thrust and account for shared IMU information. |
| Minor reporting correction | There are 100 primary scenario runs on 20 independent seed draws. The 60 correct isolations contain 20 distinct pre-detection histories. The quoted 0.53 s delay SD uses 20 seed delays. Pooling all 60 rows gives 0.52 s. | In the README results paragraph, give both denominators and identify the unit of the SD as the seed. |
| Minor interface finding | Every online module receives the full configuration, including the actual simulator current. All three motion models explicitly select the nominal current. Data-flow separation holds in execution, but the interfaces permit reading a plant-only parameter. | Qualify any claim that plant-only parameters are inaccessible. To enforce that guarantee, pass a nominal configuration without the plant current. |
| Minor software finding | The post-fault mask follows the configured onset, while the output column is always named `PositionAfter15sRMSE_m`. At 11 s and 19 s the numeric result is correct and the column label is wrong. | Use an onset-relative column name and record onset alongside the result when publishing variable-onset cases. See `benchmark_metrics.m`, lines 10 and 27. |
| Informational | Squared thrust measures an actuator-effort proxy. The residual threshold counts large modeled allocation errors. A regularized solution above the threshold alone does not prove the request was mathematically infeasible. | Use N²·s for effort and “above residual threshold” when quoting the allocation percentage. |

## Reproduction and completeness

I copied the MATLAB sources and tests to a temporary directory and ran the three original entry points there. I used separate, temporary instrumented harnesses for the diagnostic experiments. The project implementation, tests and archived outputs were left intact.

```sh
matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('tests'); run_validation; run_benchmark"
matlab -singleCompThread -batch "addpath('src'); setup_paths; run_monte_carlo"
```

- All 20 validation groups passed, including the base-MATLAB product dependency check. Python, SciPy and an independent linear-program solver were used only for independent verification.
- All five benchmark cases, 25 smoke runs, 100 primary runs and 30 secondary runs completed. Each expected case–seed combination occurs once in its batch. The smoke seeds were 101–105, the demonstration seed was 177, the primary seeds were 4201–4220 and the secondary seeds were 4301–4303. This verifies disjoint sets and retention of poor outcomes. Prior access to a seed during development cannot be reconstructed from the files.
- I compared all regenerated run, pair, geometry and summary CSVs, excluding wall-clock runtime, using absolute and relative tolerances of 1e-9. They matched, including the archived command-slew columns whose earlier correction is documented in `docs/execution_log.md`. All numeric and logical benchmark histories apart from runtime matched the saved MAT file within absolute 1e-9 and relative 1e-10.
- Independent array calculations started with truth, reference, commands, produced thrust, health, fault-index transitions and sensor flags. These reproduced the requested benchmark statistics within absolute 1e-10 and relative 1e-12 of the archived CSV. For NIS and NEES I also checked the underlying quadratic forms at every applicable update of fresh A–E runs using direct solves with innovation covariance and full posterior covariance. The archived MAT contains per-update statistics and marginal sigmas. The fresh runs provided the full covariance matrices needed for this second check.
- The finite-run guard checks finite numeric fields, maximum position error below 10 m and absolute true and estimated pitch below 1.2 rad. “Zero unstable runs” means zero guard failures on these 40 s trajectories. The guard supplies no general closed-loop stability proof. The evaluator retains a row and reason on failure. See `assert_complete_log.m` and `run_monte_carlo.m`, lines 45–82.

## Mathematical and physical verification

| Component and source | Independent finding |
|---|---|
| Rigid body and added mass · `config.m`, lines 7–16 | The six-by-six rigid matrix uses the parallel-axis shift and opposite skew off-diagonal blocks. Positive added inertia augments it. The combined numerical eigenvalues span 16.02–228.00 and the raw-coordinate condition number is 14.23. Translation, rotation and coupling carry kg, kg·m² and kg·m respectively. The upper-Cholesky solve has the correct factor order. |
| Coriolis, drag and flow · `auv_dynamics.m`, lines 12–25 and local `coriolis` | Rigid momentum uses absolute velocity. Added momentum and drag use body velocity relative to the water. Both momentum-built Coriolis matrices are skew and do zero power in their corresponding velocity. Positive diagonal linear and quadratic drag oppose relative motion. For constant NED current the body derivative is −ω×v_c. Expanding the relative added-mass acceleration gives +M_A times this derivative on the force side, as implemented. |
| Hydrostatics and frames · `auv_dynamics.m`, lines 15–25, and `ned_kinematics.m` | Body axes are forward–starboard–down. The ZYX rotation maps body velocity into NED and T maps body rates into Euler rates. Weight acts down, buoyancy up. Their forces cancel at neutral buoyancy. The 0.06 m vertical CG–CB separation gives stabilizing roll and pitch stiffness of about 85.35 N·m/rad at level attitude. Yaw has no hydrostatic stiffness. |
| Integration and actuation · `rk4_step.m`, `thruster_model.m`, `simulate_case.m`, lines 83–87 | Classical RK4 advances the coupled 12 vehicle and eight shaft states at 5 ms, with command and health fixed across each step. The 75 ms shaft lag uses a clipped derivative. Command bounds are asymmetric and a separate allocator constraint limits differences at 20 ms updates. Multiplicative effectiveness scales produced force and moment immediately. The modeled fault can therefore step produced thrust even with continuous shaft state. Fourth-order convergence applies on smooth intervals. |
| Geometry · `config.m`, thruster positions and directions, and `geometry_metrics.m` | Independently rebuilding all eight columns as unit direction and arm cross direction agreed exactly. T2 produces positive yaw (+0.89/√2 N·m per N), and T5 produces positive roll and negative pitch. Both banks together span six axes after any single removal. Raw condition numbers range from 3.33 to 4.52 and depend on wrench units. Independent box-constrained linear programs matched all 108 pure-axis extrema to 1.3e-8 in the corresponding N or N·m. Mechanical clearances, propulsor interaction and identified thrust curves are outside the model. |
| IMU, aiding and biases · `sensor_sim.m`, `ekf_estimator.m`, lines 24–45 | At the body origin, specific force is body-coordinate linear acceleration plus ω×v minus rotated gravity. Gyro measures body rate. Six biases are additive, with seeded initial offsets and increments proportional to √Δt. Bottom-track DVL observes body velocity, depth observes D, and USBL observes NED position. Measurement dimensions are 6, 3, 1 and 3. Missing packets skip their update. |
| EKF propagation · `auv_dynamics.m`, analytical derivatives, and `ekf_estimator.m`, lines 7–24 | The 18-state filter propagates mechanics with an explicit midpoint step and biases with identity dynamics. The discrete transition includes the inner midpoint derivative. Continuous velocity and bias diffusion is integrated with frozen midpoint dynamics, second-order transition approximations and Simpson weights. A separate central-difference check at 32 operating points (seed 6801, step 1e-6) gave maximum absolute discrepancies of 9.2e-10 for dynamics, 1.4e-9 for specific force and 1.3e-11 for the midpoint map. The largest relative Frobenius difference from the exact frozen-linear noise integral computed by block matrix exponential was 7.9e-7 at 10 ms. |
| Covariance correction · `ekf_estimator.m`, local `correct` | Innovation and gain use correctly ordered Cholesky solves. The Joseph update includes both covariance terms. Symmetrization and posterior Cholesky checks passed. Positive definiteness is a numerical property and does not establish statistical calibration. |
| Detection and isolation · `fault_observer.m`, lines 14–87 | Measured specific force and differentiated, bias-corrected gyro recover an inverse-dynamics wrench. Nominal minus observed wrench has the expected sign for thrust loss. Residual and regressor receive identical filtering, scaling and per-axis demeaning. Stacking pairs the same time and axis on both sides. Excitation, singular value, one-column fit, score gap and three consecutive decisions gate the first latch. The eight-column ridge solution is diagnostic. Applied health uses a smoothed single-column fit. |
| Allocation · `thrust_allocator.m`, lines 3–59 | Wrench rows are scaled by force or moment units. Estimated effectiveness scales each column of B. The dual unconstrained solve and active-set quadratic solve minimize the same positive-regularized objective about the probe. Static and slew constraints intersect per thruster. Lower and upper bound gradient signs in the release test agree with the KKT conditions. |
| Feedback · `fault_tolerant_ctrl.m` and `trajectory_generator.m` | Wrapped Euler and NED position errors generate rate targets, converted to body coordinates. Transport terms in the reference accelerations have the correct signs. The inner loop supplies proportional velocity correction and model-based bias-wrench compensation. Gains have units s⁻¹. This is a local cascaded tracking law for the tested attitude envelope. |

The marine-equation comparison uses the rigid and relative-fluid momenta separately, which matters when the body rotates in a steady inertial current. [Fossen’s marine craft model](https://www.fossen.biz/html/marineCraftModel.html)

## Ground-truth and timing boundaries

At startup the filter receives the reference-based mean. Only the plant receives the random state offset. At each IMU tick the simulation computes actual wrench and specific force from plant truth and generates the current packet. The EKF receives the packet, an interval-average nominal wrench from past commands, and an endpoint nominal wrench. The model shaft starts from zero and integrates the same commands using unit health. Its agreement with the latent plant shaft follows from matching dynamics by construction. No plant-state argument is passed. See `simulate_case.m`, lines 5–14, 26–59 and 83–87.

The observer receives the current posterior estimate, that tick’s IMU sample, nominal shaft thrust, elapsed time and configuration. The controller receives the posterior and current trajectory reference. The allocator receives the requested wrench, selected health vector, previous command and current time. Scenario selection enables adaptation in E. Fault identity, onset, actual effectiveness, true biases and dropout schedule stay in the simulation, sensor generation and evaluation. The full pre-generated random arrays never enter the online modules. The true-current field in the shared configuration is the interface exception identified above. No online function read it.

Pre-generating each sensor stream by absolute tick keeps draws aligned across dropout and feedback changes. D/E use identical plant parameters, current, initial offsets, fault, dropout and driving noise. Measurements can diverge after adaptation changes the physical trajectory. B/D/E had identical benchmark states and estimates through the detection tick. The primary delays were 1.0–2.4 s after the 15 s injection, before the 22 s dropout. Thus all three cases repeat each seed’s detection event.

## Experimental verification

For seed 177, position is the RMS of the three-dimensional NED error norm. Attitude is the RMS of the norm of componentwise wrapped Euler differences in degrees. The post window includes the onset sample. Squared effort integrates the sum of squared **produced** thrust with trapezoidal endpoint weights.

| Case | Position RMS (m) | From 15 s (m) | Attitude RMS (°) | Effort (N²·s) | Channels at slew bound (% of command steps) | Mean NEES | Mean NIS, IMU / DVL / depth / USBL |
|---|---:|---:|---:|---:|---:|---:|---|
| A nominal | .06320 | .05751 | 1.485 | 87,795 | 12.63 | 15.55 | 2.83 / 1.53 / 1.05 / 2.68 |
| B fault | .10516 | .12087 | 1.715 | 90,957 | 15.01 | 240.78 | 3.12 / 2.31 / 1.07 / 3.08 |
| C dropout | .08144 | .08676 | 1.777 | 87,991 | 12.61 | 16.35 | 2.83 / 1.53 / 1.05 / 2.68 |
| D fault + dropout, standard | .15849 | .19262 | 2.139 | 90,755 | 15.21 | 258.68 | 3.13 / 2.35 / 1.07 / 3.20 |
| E fault + dropout, adaptive | .10843 | .12540 | 2.229 | 103,977 | 19.90 | 72.33 | 3.33 / 2.92 / 1.05 / 2.83 |

Static command saturation was 0% in every demonstration. Maximum command differences divided by the control interval reached 420 N/s horizontally and 360 N/s vertically. The three faults were isolated at 16.2 s. All five cases had zero false alarms. The detection check used the first nonzero observed index against the actual health transition. NIS and NEES means and two-sided chi-square coverage used only valid sensor ticks. D/E full-run NEES coverage was 37.89% / 42.81% at nominal 95%. The samples within each run are serially correlated. See [benchmark metrics](../../results/benchmark_metrics.csv).

Across the 20 primary pairs, D achieved **0.13342 ± 0.03341 m** and E **0.09463 ± 0.02684 m** after injection (mean ± sample SD). Per-seed reductions ranged from 7.89% to 46.30%. I averaged the 20 individual percentages. All 60 faulted rows isolated T2 correctly, mean delay 1.35 s, median 1.10 s. There were zero false alarms in the 100 primary rows. Mean effort rose from 93,210 to 109,826 N²·s, while achieved moment RMS error fell from 11.51 to 5.43 N·m. The secondary sweep retained 30/30 correct isolations and 11/15 adaptive tracking wins. [Primary rows](../../results/monte_carlo_runs.csv) · [Secondary rows](../../results/secondary_fault_runs.csv)

## What explains the limitations?

**EKF overconfidence.** Before injection, all demonstration cases had mean NEES 16.02 against an ideal mean of 18. After injection it reached 375.58 in B, 404.22 in D and 106.11 in E. C, which had only the outage, reached 16.55. The filter assumes nominal shaft force in both prediction and accelerometer observation. A persistent wrench error can then appear as attitude or bias. In D, post-fault RMS error divided by its marginal sigma, pooled across axes and time, was 3.69 for angles, 3.18 for accelerometer biases and 2.87 for gyro biases. DVL supplies body velocity, gyro measures rate plus bias, and USBL supplies only intermittent position. These leave weak directions for distinguishing attitude, bias and thrust error. No formal observability rank claim follows from these residuals.

For a diagnostic D run only, I gave the EKF the realized endpoint wrench and an effectiveness-weighted interval wrench. I kept Q, R, gains, seeds and sensor draws fixed. Mean NEES fell from 258.68 to 16.60 and post-fault position RMS from .19262 to .06241 m. This is a closed-loop causal intervention using unavailable truth. It implicates missing actuation physics, while the derivative and noise-integral checks give little evidence of a numerical propagation defect. Even in A, mean IMU NIS was 2.83 for six dimensions, so the nominal innovation model also has imperfect calibration. Sensor draws are independent by construction. The persistent model error affects successive innovations, and the observer consumes an IMU sample already present in its posterior estimate. Neither circumstance justifies treating residuals as independent evidence or applying a blanket covariance multiplier.

**Repetitive commands.** The allocator intentionally commands two 20 N peak sinusoids at 0.72 and 0.91 Hz. Both signed bank modes multiply to zero healthy wrench in unconstrained allocation. An amplitude-zero replay at seed 177 left nominal post-window RMS at .05751 m while cutting nominal effort from 87,795 to 32,666 N²·s. Removing the probe changed D from .19262 to .18368 m and E from .12540 to .14962 m. D/E effort fell to 35,185 / 41,095 N²·s and detection slowed from 1.2 to 3.4 s. In E the fraction of windows passing the singular-value gate fell from 99.73% to 32.18%. These matched runs identify the major periodic component and its tracking/identification trade-off. Feedback corrections, slew and sensor noise still affect commands.

**Effectiveness bias.** Instantaneous B has rank six for eight commands. Varying the commands across a window can separate eight loss coefficients. The final E window had sufficient excitation: substituting the ideal centered loss residual into the faulted-column ridge formula gave health .3042 for an injection of .3000. The measured residual gave .4278 before health blending. I then replayed the observer on E’s fixed motion and command history. Nominal inputs reproduced final .41824. Correcting only the observer's current gave .42015. Additionally substituting true navigation states and biases gave .30168 with the same noisy IMU, or .30428 with ideal IMU. This localizes most of this example’s bias to the state/bias inputs to inverse dynamics. Ridge shrinkage, windowing, differentiated gyro timing and smoothing can also contribute. Poor excitation remains a structural risk on other motions.

**Four secondary tracking losses.** Each row below had correct isolation and zero static saturation in both production runs. The exact-health experiment gives E the injected effectiveness only after its ordinary latch. The relaxed-slew experiment removes only the allocator's command-rate limit after the latch in both arms. Physical shaft lag, shaft-rate limits and static command bounds remain active. Values are post-injection position RMSE in metres.

| Fault, seed | Standard D | Adaptive E | Delay (s) | E with exact health | Relaxed command slew D / E |
|---|---:|---:|---:|---:|---:|
| T1 70%, 4301 | .0466 | .0476 | 1.4 | .0413 | .0470 / .0408 |
| T1 70%, 4302 | .0516 | .0523 | 2.6 | .0550 | .0522 / .0547 |
| T2 45%, 4302 | .0588 | .0651 | 2.4 | .0672 | .0583 / .0644 |
| T5 70%, 4302 | .0684 | .0757 | 1.2 | .0775 | .0680 / .0741 |

For T1/4301, either intervention individually reversed the loss. For the other three, neither better post-latch health nor removing command slew individually restored a win. All four production E runs improved full-run moment and attitude RMS. The allocator minimizes modeled wrench error with regularization, whereas position RMS also depends on navigation, the cascade and the outage. These are genuine counterexamples to a universal tracking benefit. The diagnostics do not uniquely assign the remaining errors among those coupled effects.

## Independent stress runs

I used four seeds outside every project seed list. Each row is one new matched D/E pair with the usual route, T2 fault and 22–27 s USBL outage. I selected all perturbations before running them. The temporary harness sent plant coefficients to both plant integration and truth-based specific-force generation, and sent perturbed measurement noise only to sensor generation. Nominal models, covariance assumptions, gains, probes and observer thresholds stayed fixed. Multipliers below refer to the shipped configuration. Unspecified loss and onset are 70% and 15 s.

| Seed and perturbation | Standard post RMS (m) | Adaptive post RMS (m) | Paired reduction | Delay in both (s) | Mean NEES D / E |
|---|---:|---:|---:|---:|---:|
| 7501 · half current, onset 11 s | .08507 | .09368 | −10.13% | .9 | 470 / 576 |
| 7502 · 1.5× current, linear and quadratic drag +15% | .19113 | .14669 | 23.25% | 1.1 | 563 / 372 |
| 7503 · all four sensors’ white-noise SD ×1.5, 50% loss | .10101 | .10048 | 0.53% | 1.2 | 84 / 57 |
| 7504 · 1.3× current, added mass +10%, 85% loss at 19 s | .24709 | .10837 | 56.14% | 1.3 | 402 / 230 |

For 7504 I rebuilt total plant mass and its Cholesky factor. For every pair I scored from the actual onset and checked the original completion guard. All eight runs completed and correctly isolated T2. All four adaptive runs used more squared thrust. The higher-noise, 50%-loss pair had a tracking difference of only 0.53 mm. The early, weak-current pair worsened both tracking and consistency under adaptation. These four deliberately varied conditions establish sensitivity and counterexamples. They provide no population failure probability or separate estimate for each perturbation.

## Portfolio decision

Publish the matched-seed result, the extra effort, the fault-period covariance limitation and at least one losing case together. Clarify the detection denominator, the ground-truth interface guarantee and the variable-onset metric label. The simulated plant and control law support the stated undergraduate demonstration. Hydrodynamic coefficients are illustrative, sensing is idealized, the observer assumes one persistent fault, and the study provides no tank or sea-trial validation.

**CONDITIONAL PASS: Minor corrections required.**
