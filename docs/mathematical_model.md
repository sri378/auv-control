# Mathematical model

The vehicle dynamics and sensor models below are shared by the experimental configurations. The dynamics-driven EKF and fault-aware control equations describe earlier comparisons. For the final 15-state inertial ESKF and bounded integral controller, see [navigation mathematics](verification/mathematical_audit.md), [integral control equations](reports/stage_e_math.md) and the [feedback control architecture](operational_architecture.md).

## Coordinates and dynamics

Inertial axes are North, East and Down. Body axes are forward, starboard and down. The body origin is a fixed reference point, with CG and CB measured from it. Pose is `[N,E,D,φ,θ,ψ]ᵀ` and velocity is `ν = [vᵀ,ωᵀ]ᵀ = [u,v,w,p,q,r]ᵀ`. Positions are in m, angles in rad, linear velocities in m/s and angular velocities in rad/s. Angular wrap is componentwise to `[-π, π)`.

Define `S(a)b = a × b`. The body-to-NED rotation is `R = Rz(ψ) Ry(θ) Rx(φ)`. The Euler-rate matrix T has rows `[1,sinφ tanθ,cosφ tanθ]`, `[0,cosφ,−sinφ]` and `[0,sinφ/cosθ,cosφ/cosθ]`. Kinematics are `η̇ = blockdiag(R,T)ν`. Euler coordinates have a singularity at `cosθ = 0`. The reference pitch is within ±0.11 rad and the evaluation guard requires true and estimated pitch to remain within ±1.2 rad. Euler attitude RMSE uses componentwise wrapped differences.

For spatially uniform steady NED current `vᶜ`, define `νc = [Rᵀvᶜ,0]ᵀ` and `νr = ν − νc`. The rigid-body terms act on absolute body motion. Added mass and drag act on relative flow.

```text
M_RB ν̇ + C_RB(ν)ν + M_A ν̇r + C_A(νr)νr + D(νr)νr + g(η) = τ
ν̇c = [−S(ω) Rᵀvᶜ, 0]ᵀ
M   = M_RB + M_A
τ_b = C_RB(ν)ν + C_A(νr)νr + D(νr)νr + g(η) − M_A ν̇c
ν̇   = M⁻¹(τ − τ_b)
```

Code evaluates the last line with a Cholesky solve. The rigid-body mass matrix has diagonal blocks `mI` and `I_CG − mS(r_G)^2`. Its off-diagonal blocks are `−mS(r_G)` and `mS(r_G)`. For momentum `[a;b] = M_* ν_*`, use `C = [0,−S(a);−S(a),−S(b)]`. It is skew symmetric so `ν_*ᵀ C ν_* = 0`. Drag is `(d_L + d_Q ⊙ |νr|) ⊙ νr` and dissipates relative-motion energy. The hydrostatic wrench on the left side is `[f_B−f_W; r_B×f_B − r_G×f_W]`, where `f_W = mRᵀ g_n`, `f_B = (B_f/g)Rᵀg_n` and `g_n = [0,0,g]ᵀ`. Neutral buoyancy cancels net force. CB above CG generates a restoring roll and pitch moment.

The plant integrates 12 vehicle states and eight actuator states jointly with fixed-step RK4 at 200 Hz. Commands and fault effectiveness are held across each integration interval. RK4 order is tested on a smooth segment of the drag law. Crossing a zero in the relative velocity reduces the smoothness of the right-hand side for a finite-step convergence test.

## Illustrative parameters

These parameters describe a simulated inspection-class vehicle. Vehicle coefficients have no experimental calibration.

| Parameter | Value | Units and meaning |
|---|---|---|
| Mass | 145 | kg |
| CG inertia diagonal | 12, 19, 23 | kg·m², roll/pitch/yaw |
| CG and CB offsets | (0,0,0.025), (0,0,−0.035) | m from body origin |
| Gravity and buoyancy | 9.81, 1422.45 | m/s² and N |
| Added mass diagonal | 38, 69, 83, 4, 8, 9 | kg for translation, kg·m² for rotation |
| Linear drag diagonal | 34, 49, 57, 8, 11, 12 | N/(m/s) or N·m/(rad/s) |
| Quadratic drag diagonal | 47, 74, 83, 8, 12, 14 | N/(m/s)² or N·m/(rad/s)² |
| True NED current | (0.16, −0.09, 0.025) | m/s |
| Estimated-model NED current | (0.14, −0.07, 0.02) | m/s, prescribed environmental mismatch |
| Horizon and plant step | 40, 0.005 | s |

Thruster coordinates and positive directions are in body axes. Every horizontal direction below is divided by √2. T5–T8 have positive thrust in +z. The 6 × 8 matrix has columns `[dᵢ; rᵢ×dᵢ]`.

| Thruster | Position (m) | Positive direction |
|---|---|---|
| T1 | (0.55, 0.34, 0) | (1, −1, 0)/√2 |
| T2 | (0.55, −0.34, 0) | (1, 1, 0)/√2 |
| T3 | (−0.55, 0.34, 0) | (1, 1, 0)/√2 |
| T4 | (−0.55, −0.34, 0) | (1, −1, 0)/√2 |
| T5 | (0.45, 0.30, 0) | (0, 0, 1) |
| T6 | (0.45, −0.30, 0) | (0, 0, 1) |
| T7 | (−0.45, 0.30, 0) | (0, 0, 1) |
| T8 | (−0.45, −0.30, 0) | (0, 0, 1) |

| Actuator parameter | Horizontal | Vertical |
|---|---:|---:|
| Reverse / forward command (N) | −105 / 145 | −85 / 115 |
| Slew limit (N/s) | 420 | 360 |
| Shaft lag (s) | 0.075 | 0.075 |

The shaft-equivalent thrust follows a first-order lag with a clipped derivative. Actual thrust is `αᵢsᵢ`, where `sᵢ` is shaft-equivalent thrust and effectiveness `αᵢ ∈ [0,1]`. A loss in effectiveness scales the produced thrust immediately. The allocator constrains commanded thrust and command slew. The plant independently limits shaft response. Geometry metrics report singular values and condition numbers in the raw mixed-unit coordinates, plus pure-axis bounds with other wrench components held at zero. These static bounds exclude lag and slew and cannot generally be attained simultaneously.

## Sensor models and dynamics-driven EKF

The IMU and DVL reference point is the body origin. The simulated DVL is bottom-track and measures body-frame velocity relative to the seabed whenever scheduled. Depth is positive down. USBL supplies an absolute NED fix at its sample time. The nominal sensor model assumes synchronous clocks, immediate delivery, white independent measurement noise and no installation offsets. The transport stress conditions introduce delivery delay and loss.

| Input | Rate | Measurement noise (1σ) |
|---|---:|---|
| Specific force | 100 Hz | 0.035 m/s² per axis |
| Gyro | 100 Hz | 0.003 rad/s per axis |
| DVL | 20 Hz | 0.020 m/s per axis |
| Depth | 10 Hz | 0.025 m |
| USBL | 2 Hz | 0.14 m north/east, 0.18 m down |

Initial accelerometer and gyro bias standard deviations are 0.030 m/s² and 0.004 rad/s per axis. Their discrete random walks use intensities 0.0015 m/s²/√s and 0.00012 rad/s/√s. Tick 0 is sampled for every sensor. In the original faulted benchmark, the acoustic blackout covers `[22,27)` s, removing ten fixes including the one at 22 s. Fixed draws at every scheduled slot preserve corresponding noise samples across scenarios.

The 18-state vector appends `[b_a;b_g]` to the plant pose and velocity states. Its 1σ initial uncertainties per axis are 0.14 m for position, 0.035 rad for orientation, 0.08 m/s for linear velocity, 0.022 rad/s for angular velocity and the bias deviations above. The truth starts at a seeded draw around the known reference-based mean. The filter starts at that mean with zero initial biases. The dynamics-driven EKF uses the same predict/update sequence at 100 Hz. A nominal command-driven shaft model provides the interval-average wrench for midpoint state propagation and the endpoint wrench for the IMU measurement model. The IMU is used once as a joint observation of specific force and gyro rate.

```text
h_IMU(x) = [ v̇ + ω×v − Rᵀg_n + b_a ; ω + b_g ]
h_DVL(x) = v
h_depth(x) = D
h_USBL(x) = [N,E,D]ᵀ
```

The Jacobian of the explicit midpoint map is `I + Δt A_mid (I + Δt A_start/2)` for the 12 mechanical states. The covariance prediction adds a Simpson approximation to the integral of the continuous process covariance under frozen midpoint linearization. The continuous driving standard deviations on linear and angular acceleration are 0.23 m/s²/√Hz and 0.30 rad/s²/√Hz per axis, equivalently m/s/√s and rad/s/√s as velocity diffusion. Bias walk matches the simulated intensities. Position and angles receive process uncertainty through integration of velocity. Measurements use Cholesky solves, Joseph covariance updates, symmetrization and a positive-definiteness check. The code checks analytical dynamics and IMU Jacobians against central finite differences.

The accelerometer couples horizontal acceleration, attitude and bias. Gyro updates constrain angular rate plus bias. Direct heading is unavailable, and bottom-track DVL constrains body velocity. Absolute horizontal position and some heading information depend on USBL and observability through trajectory excitation. During blackout the filter propagates and updates with inertial, depth and DVL observations. Unmodelled thrust loss introduces correlated residuals and persistent estimation errors. NIS (dimensions 6/3/1/3) and NEES (dimension 18) are diagnostic statistics. The approximately 95% chi-square reference applies to individual samples under the ideal model. Time-correlated samples should be interpreted descriptively.

## Proportional tracking cascade and allocation

The reference is a circular helix with 3.1 m radius, one turn in 40 s, initial depth 2 m and 0.115 m/s descent. Its roll is `0.09 sin(2s)`, pitch is `0.11 cos(s)` and yaw is `s + 0.22 sin(2s)`, with phase `s = 2πt/40`. The code differentiates these profiles and the Euler-rate map for feedforward. There is no discontinuous in-mission reference. Initial forward velocity is close to reference velocity while the actuator starts at zero.

In the original proportional cascade, the outer loop adds axis-wise pose feedback to the reference inertial velocity and Euler rates, then converts the targets to body velocities. Inner-loop velocity feedback plus transported reference acceleration gives a desired body acceleration. The dynamics compensate estimated drag, current, Coriolis and restoring wrench. Each gain has units s⁻¹. Position gains are [0.92,0.92,1.15], attitude gains [1.65,1.65,1.4] and velocity gains [2.9,2.9,3.2,4.1,4.1,3.8]. Inner gains are faster than the outer gains and slower than the shaft response of about 13.3 s⁻¹. The control period is 0.02 s. Proportional feedback is used in each loop.

Let `G = S_w⁻¹ B diag(α̂)` and `y = S_w⁻¹τ`. Wrench scaling `S_w` uses [100,100,100] N and [40,40,70] N·m. The allocation objective is

```text
minimize    ‖Gu − y‖² + λ ‖W^(1/2)(u − u_probe)‖²
subject to  max(u_min,u_prev − slew·Δt) ≤ u ≤ min(u_max,u_prev + slew·Δt)
```

The penalty uses `λ = 0.002/100²` in the N-valued command objective and `Wᵢᵢ = 1/max(α̂ᵢ,0.18)²`. With no active bounds, solve in six dimensions with `W⁻¹Gᵀ(GW⁻¹Gᵀ + λI)⁻¹` for the departure from probe. On the bounds the active-set solver uses feasible steps and releases bounds according to the KKT gradient. The allocation flag marks weighted residual norm > 0.025 at the requested operating point. Achieved wrench is independently computed from actual thrust. The tracking request is based on instantaneous feedback and feedforward.

Two nominal null-space modes have 20 N peak per channel at 0.72 and 0.91 Hz. Their signs are [1,1,−1,−1] for T1–T4 and [1,−1,−1,1] for T5–T8. Constraints and unequal health can make this excitation visible in net wrench. All five original benchmark scenarios include the same probing policy. The final controller sets the probe amplitude to zero.

## References

- Thor I. Fossen, marine craft equations and relative flow formulation. [Fossen’s Marine Craft Model](https://www.fossen.biz/html/marineCraftModel.html)
- Thor I. Fossen, *Handbook of Marine Craft Hydrodynamics and Motion Control*, 2nd edition, Wiley, 2021. [Publisher edition](https://onlinelibrary.wiley.com/doi/book/10.1002/9781119575016)

## Earlier fault-aware navigation and control

The initial and corrected dynamics-driven comparisons use the nominal unit-health model above. The optimised filter estimates delivered force as \(s_i\hat\alpha_i\), using an independently integrated shaft state \(s_i\), commanded thrust, nominal 75 ms lag, travel limits and rate limits. It averages the estimated wrench for the prediction interval and uses its endpoint for the specific-force observation. Both use the last observer output available before the current IMU update. The observer then processes the new estimate and packet. Its updated health can affect the next command and subsequent navigation interval. The explicit offline oracle replaces both wrench inputs with plant wrench for one bench comparison. It is available only by deliberate diagnostic selection.

For the uncertainty model, let \(e\) be a unit-covariance perturbation, with the prior observer's per-thruster standard deviations included in the columns of \(G\) and \(D_a\). \(G\) is the sensitivity of the midpoint state step to \(B\operatorname{diag}(\bar s)\,\delta\alpha\) through \(M^{-1}\). \(D_a\) is the direct specific-force sensitivity through \(M^{-1}B\operatorname{diag}(s_{\rm end})\). For the IMU update, write the predicted state error as \(\delta x_0 + Ge\) and innovation as \(H\delta x_0 + (HG+D_a)e + v\). With \(P_0=\operatorname{cov}(\delta x_0)\) and \(L=HG+D_a\), the implementation uses

```text
S = H P0 H' + R + L L'
K = (P0 H' + G L') / S
P = (I−KH) P0 (I−KH)' + K R K' + (G−KL)(G−KL)'
```

This preserves the shared interval/measurement effect without counting two independent health disturbances. It approximates the residual-derived perturbation as independent of the prior state error across updates. The same IMU stream contributes to both navigation and identification over time, and a persistent health error can be correlated between updates. The filter does not model that cross-time dependence or calibrated uncertainty in hydrodynamics. Pointwise chi-square bands and between-seed intervals are therefore used to evaluate this approximation.

The post-isolation regression aligns gyro differences and trapezoid averages of endpoint linear acceleration and bias wrench to each IMU interval. The shaft regressor uses that same interval. It retains the per-axis intercept removal and matched filtering. The fit uses only the identified column once latched, with a ridge of 0.01 per sample in scaled coordinates and an excitation floor. Residual score sums grouped over approximately twice the filter time constant estimate a conditional standard error. Its value is capped at 0.5 effectiveness units and reduces the update gain as \(0.42/[1+(\mathrm{SE}/0.15)^2]\). Weak excitation holds the estimate. These errors measure local regression uncertainty and do not certify identification.

The smooth allocator normalizes thrust penalties by (100 N)², retains the established six wrench scales, and draws its health weight from the estimated effectiveness. Its extra weights are 0.022 on absolute weighted thrust, 0.28 on change from the previous command, and 0.23 on tracking the requested probe along the two orthonormal nominal null modes. The active-set solver applies the existing asymmetric static limits and per-step slew. In each arm the sinusoidal probe remains at 20 N peak until isolation, then approaches 4 N peak with a 0.8 s time constant. The optimised comparator’s outer position, outer attitude and inner velocity gains are 1.20, 1.15 and 0.90 times the archived gains, respectively. The detector in that optimised comparison requires two consecutive qualified decisions and estimated loss at least 0.18. Other pre-isolation checks retain the verified settings.
