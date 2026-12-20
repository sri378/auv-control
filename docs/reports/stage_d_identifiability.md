# Stage D joint actuator and disturbance identifiability

## Measurement experiment

This offline calculation holds fixed the recorded commands of the healthy 20 N, arm E development runs with seed 8501, first at matched actuator parameters and then at the full strong actuator perturbation. Three 2.4 s windows end at 3, 13 and 24 s. The first samples are at 0.61, 10.61 and 21.61 s. These local experiments examine information available from the existing IMU and aiding sensors. They do not provide population detection rates. The nominal trajectory, parameter values and shaft force used as the linearization point are simulation truths available to the analyst only. An implementable detector would need to predict the shaft from commands and use estimated navigation states or measurement innovations.

For thruster \(i\), let \(b_i\) be the magnitude of the command bound in its direction, \(d\) the dead zone, \(p\) the exponent, \(\ell_i\) the lag, \(e_i\) the effectiveness and \(g\) the common output scale. With the bounded command \(u_i\), the model is

\[
q_i=\operatorname{sign}(u_i)b_i\left(\frac{(|u_i|-d)_+}{b_i-d}\right)^p,\quad
\dot s_i=\operatorname{clip}((q_i-s_i)/\ell_i,-r_i,r_i),\quad
w=B\,g\operatorname{diag}(e)s+w_{\rm env}.
\]

In the active command range, \(\partial_d q_i=pq_i[(b_i-d)^{-1}-(|u_i|-d)^{-1}]\) and \(\partial_p q_i=q_i\log[(|u_i|-d)/(b_i-d)]\). The code uses the inactive-side slope at the cutoff and zeros the derivative while the slew rate is clipped. The dead-zone coordinate at zero denotes the right-hand derivative. Off the slew limit, the perturbation obeys

\[
\delta\dot s_i=(\delta q_i-\delta s_i)/\ell_i
            -(q_i-s_i)\delta\ell_i/\ell_i^2 .
\]

Thus a settled command contributes no local lag signal. A change in dead zone or exponent can resemble a loss at a fixed command magnitude. Multiple magnitudes help distinguish the two mapping changes. Signed commands and transients contribute through both the map and the shaft history. The eight command channels have separate bounds and slew limits. Their lag changes in the implemented severity family are unequal multiples of one common severity. A second fit frees all eight lags to test dependence on that family restriction.

## Exact ambiguity and disturbance assumptions

Scaling every effectiveness by a common factor and dividing \(g\) by the same factor preserves every produced force, every rigid-body trajectory and every sensor output under the same commands, wherever both parameter sets are admissible. Locally at the healthy point \(g=e_i=1\), \(J_g=\sum_i J_{e_i}\). Unknown common scale costs at least one effectiveness dimension even under perfect excitation. Sensitivity of a single degraded channel remains possible if the competing model permits one loss plus a shared scale. This assumption constrains the hypothesis set. A separate unrestricted gain per motor would duplicate each corresponding effectiveness direction.

The fitted environmental nuisance basis comprises six constant body forces and moments, three constant NED current offsets, one oscillatory-current amplitude and one shared quadratic/cross-drag amplitude. The latter two use the strong environment profiles in the existing perturbation model, differentiated about the zero-amplitude baseline. Current derivatives include rotating-body current effects and the added-mass response to changing inertial current. Such a basis cannot span every external load. If an arbitrary six-axis disturbance may vary at every tick, it can exactly cancel the wrench signature of any effectiveness history. Motion alone then cannot identify its source.

## Sensor weighting and numerical conventions

The plant tangent equations propagate free initial pose, velocity, eight shaft states, six constant IMU biases and the named parameter perturbations. Shaft sensitivities use the same piecewise RK4 recursion as the plant. Vehicle sensitivities use the endpoint trapezoidal rule at 5 ms. The specific-force derivative includes the immediate translational acceleration from the applied force as well as the state derivative. Gyro measures angular velocity. Body velocity, depth and position enter only at available DVL, depth and USBL epochs. Both selected profiles have zero aiding delay or packet loss. The linearization has an independent check against a nonlinear RK4 perturbation of T2 effectiveness, lag, dead zone and exponent in the first window of each profile.

An IMU axis has sensor-error covariance \(\sigma^2 I+q[\min(t_i,t_j)]\) across its 240 epochs, using the simulated sensor white noise, bias random-walk variance rate and elapsed time from the window's first sample. The initial bias is fitted freely. Whitening uses a Cholesky solve for each axis. Independent aiding rows use their configured measurement standard deviations. Projection removes the span of the whitened initial-state, initial-shaft and initial-bias columns. The subsequent conditional effectiveness fit projects out the actuator and environmental nuisance columns as well. Singular values are given on the full stacked window without a sample-count divisor.

Parameter units matter for conditioning. A unit column stands for unit fractional effectiveness or global gain, the strong lag increment (0.065 s times the channel-specific factor), 7 N dead zone, 0.27 change in exponent, 10 N or 2 N·m steady body load, 0.10 m/s constant current, or one full strong oscillatory-current or drag perturbation. The rank cutoff is \(10^{-8}\sigma_1\) for the reported spectra. Nuisance projection retains directions above the standard dimension-times-floating-point-resolution cutoff. The reported nonzero condition number excludes the null singular values. Pairwise comparisons fit the competing loss on [0,1] to a 0.70 loss on the target channel after projecting the specified nuisance basis. Whitened separation is an idealized local sensor-space distance. Extending a derivative to 70% loss with an unknown onset, nonlinear motion and online parameter estimation cannot give a calibrated alarm probability.

[Analysis source](../../experiments/stage_d/stage_d_sensitivity.m) · [Actuator model](../../src/dynamics/mismatch_actuator.m) · [Environmental model](../../src/dynamics/mismatch_vehicle.m) · [Sensor model](../../src/navigation/sensor_sim.m)

## Development-data handling

During source inspection a full-file read of the nominal configuration displayed a legacy reserved-seed declaration. This was a protocol deviation. No reserved draw was simulated, no holdout result was opened, and the declaration played no role in choosing these scheduled development runs, models or windows.

## Numerical findings

All six effectiveness-only matrices had rank 8/8. With shared lag, dead zone, exponent and the 11 environmental columns added, the fixed-scale matrices had rank 22/22. Freeing common scale gave rank 22/23 in every window. The scale-column identity held to relative error below \(5.8\times10^{-14}\). Independent lags increased the rank to 29/30, retaining the same exact ambiguity. The conditional effectiveness matrices had rank 7/8 under both lag assumptions. The two first-window directional finite-difference checks had relative IMU errors of 0.00812% (matched) and 0.00283% (strong). The modeled shaft replay agreed with the selected plant trajectory to within \(7.2\times10^{-15}\) N. [Numerical checks](../../results/stage_d/sensitivity/checks.csv)

| Profile | Window end (s) | Joint smallest nonzero singular value | Joint nonzero condition number | Conditional T2 norm retained | T2 vs nearest alternative, effectiveness only | T2 vs nearest alternative, shared nuisances | T2 vs nearest alternative, independent lags |
|---|---:|---:|---:|---:|---:|---:|---:|
| Matched | 3 | 0.489 | 1,120 | 42.9% | 244.44 | 107.25 | 97.26 |
| Matched | 13 | 0.308 | 1,900 | 20.6% | 169.67 | 34.86 | 32.00 |
| Matched | 24 | 0.144 | 3,394 | 68.8% | 94.42 | 40.29 | 29.57 |
| Strong actuator | 3 | 0.336 | 1,047 | 16.1% | 132.28 | 23.25 | 19.84 |
| Strong actuator | 13 | 0.324 | 1,313 | 14.5% | 138.85 | 21.31 | 12.74 |
| Strong actuator | 24 | 0.123 | 2,552 | 38.7% | 77.35 | 27.34 | 17.39 |

The joint columns above include free common scale and the shared lag shape. T2 norm retained uses the same nuisance subspace. Under strong actuator mismatch at 3 s the conditional effectiveness singular values were 82.12, 74.00, 45.98, 27.44, 23.49, 15.37, 11.54 and \(1.17\times10^{-12}\). The nearest competing channel under these shared nuisances was T3 at 3 and 24 s, and T7 at 13 s. Dead-zone and exponent columns had cosine 0.854–0.972 across the matched windows, making separate estimates especially sensitive to error there. The strong-mismatch cosines were −0.589, 0.644 and 0.374. These changes depend on the operating point and commands. The joint spectra include directions with less than one unit of whitened response per unit parameter perturbation, despite numerical independence. [All singular values](../../results/stage_d/sensitivity/spectra.csv) · [All eight single-loss alternatives](../../results/stage_d/sensitivity/separation.csv) · [Parameter correlations](../../results/stage_d/sensitivity/correlations.csv)

## Scope of the correction

To check how well a nominal tangent covers the *finite* healthy mismatch, we reconstructed the nominal shaft from the strong run's command history and compared its wrench with the actual healthy applied wrench offline. In the baseline observer's scaled, filtered, mean-centered coordinates, the physical residual norms were 1.912, 1.808 and 0.872 for the three windows. A least-squares fit of the nominal common lag-shape, dead-zone, exponent and scale tangents left 0.258, 0.242 and 0.194, respectively (13.5%, 13.4% and 22.2% of the original norm). Eight freely fitted effectiveness columns alone left 43.6%, 32.0% and 50.5%. These are unrestricted local least-squares fits to the physical component of the residual. The known heterogeneous lag shape gives the offline fit additional information. A deployable uniform-lag approximation, errors in the inferred wrench, hypothesis bounds and incomplete post-onset windows can change the result. [Physical residual coverage](../../results/stage_d/sensitivity/healthy_tangent_coverage.csv)

**Recommendation.** Evaluate one monitoring-only comparator. Give the healthy model and each single-loss model the same restricted shared actuator nuisance directions, predicted causally from commands. Score the additional evidence for one lost thruster after fitting the healthy response. Use a uniform lag direction when the channel-specific lag pattern is unavailable. Most of the measured healthy physical residual fell into the tested shared nuisance subspace, and individual T2 alternatives retained distinct local sensor signatures after projection. Those findings justify a development comparison. They supply neither a calibration for the baseline thresholds after projection nor evidence for activating reallocation. Unknown common scale, arbitrary varying wrench, model error outside the chosen family and the tested sample of six windows limit the conclusion.
