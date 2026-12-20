# Inertial navigation mathematics and numerical verification

## State, frames and sensors

NED is a locally flat, inertial frame with gravity vector `gN = [0; 0; g]`. The body axes are forward, right and down. The sensor model places all sensors at the modeled origin, with axes aligned to the body. It simulates a bottom-locked DVL, hydrostatic depth in metres and absolute USBL position in NED. Earth rotation, lever arms, clock drift and sensor misalignment are outside this model. These assumptions follow the existing simulator and define the scope of the validation. [Vehicle dynamics](../../src/dynamics/auv_dynamics.m) · [Sensor generation](../../src/navigation/sensor_sim.m)

Use the nominal state `(p, v, q, ba, bg)` with position and velocity in NED. The accelerometer and gyro biases are in body axes. The scalar-first Hamilton unit quaternion represents the active body-to-NED rotation `R`. A quaternion product applies the right factor first. The small error lives in 15 coordinates ordered `(δp, δv, δθ, δba, δbg)`. The additive errors are truth minus estimate and `Rtrue = R Exp(δθ)`. Here `Exp` is the rotation-matrix exponential of the cross-product matrix. Thus δθ is local to the estimated body axes. The benchmark uses ZYX angles in the order roll, pitch, yaw only at its legacy interfaces. The quaternion sign pair represents a single attitude. [Solà, *Quaternion kinematics for the error-state Kalman filter*](https://arxiv.org/abs/1711.02508)

The simulation computes `fm = v̇Body + ω × vBody − RᵀgN + ba + na` and `wm = ω + bg + ng`. Differentiating `v = R vBody` gives the propagation equations directly. With `f = fm − ba` and `w = wm − bg`,

```
ṗ = v
v̇ = R f + gN
q̇ = ½ q ⊗ [0, w]
ḃa = 0, ḃg = 0                 (nominal conditional means)
```

A vehicle at rest, at arbitrary attitude, measures `−RᵀgN` after bias removal. Feeding specific force into the acceleration equation produces zero acceleration in this case. The current IMU can supply a controller body-rate estimate `wm − bg`. A controller or fault detector reading the IMU does not create a second independent Kalman observation.

## Linearization and noise units

Define `[u]x v = u × v`. Differentiating attitude on the right gives the following linear equations. State-independent bias random walks have independent driving increments `dWa` and `dWg`.

```
δṗ = δv
δv̇ = −R[f]x δθ − R δba − R na
δθ̇ = −[w]x δθ − δbg − ng
dδba = saWalk dWa
dδbg = sgWalk dWg
```

The corresponding continuous noise gains for accelerometer and gyro white inputs are `−R` in velocity and `−I` in attitude. The bias noise gains are identities in the respective bias subspaces. For a continuous white-noise model with spectral covariance `Qc`, the step covariance is `∫ Φ(t1,s) G(s) Qc G(s)ᵀ Φ(t1,s)ᵀ ds`. Here `Φ` is the local state-transition matrix. A frozen-coefficient exponential integral or a convergent positive-weight quadrature provides a reference for codes adopting this model.

The simulator instead draws one independent accelerometer and gyro error with standard deviations given per IMU sample. It adds bias increments with standard deviations proportional to `sqrt(h)` per sample of duration `h`. These definitions determine two different time scalings. For an IMU reading held once over one interval, the terminal velocity variance from acceleration noise alone is `sa² h²` per axis, whereas bias variance grows by `saWalk² h`. Treating a per-sample variance as a spectral density overstates that velocity variance by a factor of `1/h`. A continuous-equivalent white acceleration density `sa² h` matches the terminal velocity variance but yields `sa² h⁴/3` in position. A held acceleration sample yields `sa² h⁴/4` in position and `sa² h³/2` for position–velocity cross covariance. The finite-sample and continuous models are distinct at this order.

For one input held per step, form the deterministic map `X1 = M(X0,u,h)`, its local derivative `Φ = ∂(M(X0 ⊕ e,u) ⊖ X1)/∂e`, and an input Jacobian `B = ∂(M(X0,u+du) ⊖ X1)/∂du`. Here the difference uses a relative rotation logarithm and Euclidean subtraction for the other components. The contribution of sample noise is `B diag(sa² I,sg² I) Bᵀ`. Either sign convention for all six noise columns gives this covariance. The bias walk must also enter with the timing adopted for its increments. A newly sampled bias jump at the right endpoint affects the terminal biases alone if the left sample drives the interval and the previous bias has already been propagated. When a right-end sample drives the interval, its sampled bias already contains the new jump, creating cross covariance with that increment. Omitting this term is an approximation with identifiable order. Integrating overlapping adjacent averages as independent samples would count the shared random draw incorrectly. Epoch zero has no preceding interval. [IMU sampling and bias walk](../../src/navigation/sensor_sim.m)

## Aiding, injection and reset

| Aiding | Predicted value | Nonzero blocks in H |
| --- | --- | --- |
| Bottom-track DVL | `vB = Rᵀv` | `Hv = Rᵀ`, `Hθ = +[vB]x` |
| Pressure depth | `p(3)` | `Hp = [0 0 1]` |
| USBL position | `p` | `Hp = I` |

The DVL sign follows by differentiating `Exp(−δθ)Rᵀ(v+δv)`. Use residual `r = z − h(X)`, innovation covariance `S = HPHᵀ + V`, and a Cholesky solve for `K = PHᵀ S⁻¹`. The normalized innovation squared is `rᵀ S⁻¹ r`. Correct using `d = Kr`, add the Euclidean components and multiply `qnew = normalize(q ⊗ Expq(dθ))`. Normalize only the quaternion state. Form Joseph covariance `Pj = (I−KH)P(I−KH)ᵀ + KVKᵀ`.

The new attitude error is the logarithm of `Exp(−dθ) Exp(dθ+e)`. Its derivative at `e=0` is the SO(3) right Jacobian. For `a = norm(dθ)` and `A = [dθ]x`,

```
Jr(dθ) = I − (1−cos(a))/a² A + (a−sin(a))/a³ A².
```

Use the small-angle limits 1/2 and 1/6 for the coefficients, preferably with series when direct evaluation suffers cancellation. Set `Pnew = J Pj Jᵀ`, with the attitude block of `J` equal to `Jr` and all remaining diagonal entries equal to one. This transformation rotates attitude cross covariance as well as its marginal. Each subsequent nonlinear observation linearizes at the updated nominal state. Use symmetric covariance storage and treat a failed positive-definiteness check as a run failure. [Solà, Deray and Atchuthan, *A micro Lie theory for state estimation in robotics*](https://arxiv.org/abs/1812.01537)

## Observability under the simulated sensing geometry

At exact static hover with `w=0`, `v=0` and all three aids, a locally invisible perturbation has `δp=δv=0`, hence `δba=−[f]x δθ`. Differentiating this condition gives `[f]x δbg=0`. There are four independent invisible directions for constant linearized dynamics and noiseless continuous aiding. Three correspond to a free initial rotation error with the compensating accelerometer bias. One corresponds to free gyro bias along gravity, which drives a growing yaw error. At level attitude, two of these are tilt–horizontal-bias ambiguities, and yaw and vertical gyro bias provide the other two. Acquiring more identical hover samples cannot eliminate these directions. A covariance prior can assign a finite variance to an unobservable direction.

During sustained level motion, `[vB]x` supplies sensitivity only perpendicular to the measured body velocity. If repeated absolute positions resolve the NED velocity direction, a moving vehicle can gain heading information. Rotations and changing specific force can also separate some tilt and bias combinations. The conditioning depends on motion, excitation, aiding cadence and gaps. Losing absolute horizontal fixes leaves a global horizontal translation and a common yaw rotation of the horizontal trajectory and attitude invisible to DVL and depth alone. Losing all aids permits unrestricted inertial drift. Bias-limited velocity drift grows approximately linearly in time and position drift quadratically under a constant acceleration error. A full-trajectory rank or calibrated-heading claim requires actual trajectory-dependent sensitivity and noise analysis.

## Initialization, controller adapter and comparison coordinates

The legacy state represents `(p, eZYX, vBody, wBody, ba, bg)`. At the nominal orientation, let `T` convert body angular velocity to ZYX angle rates. For the first-order pushforward into the ESKF prior and common comparison coordinates,

```
δθ    = T⁻¹ δe
δvN   = R δvBody − R[vBody]x T⁻¹ δe
δpN   = δp
```

Multiplying the legacy covariance by the entire Jacobian and its transpose retains attitude–velocity covariance, including a nonzero coupling even when the old covariance is diagonal. The local ESKF prior discards the independent rate prior because no gyro rate is estimated as a state. The controller uses `[p; eZYX(R); Rᵀv; wm−bg]` with the two bias estimates appended when the fault detector requires its legacy input layout. Body-rate readout uncertainty differs from the marginal gyro-bias uncertainty.

For offline consistency use `[ptrue−p; vNtrue−v; Log(RᵀRtrue); batrue−ba; bgtrue−bg]`. For a common 9-state comparison across arms, slice the NED position/velocity and local attitude covariance after transformation. Marginal NEES on a 3-vector uses its own 3×3 marginal before solving. Full NEES divides by the estimator dimension for a dimension-normalized score. A 95% region for dimension d uses a chi-square quantile with d degrees of freedom. Temporal coverage and NIS are descriptive summaries per seed. Sensor records reused during replay are not independent measurements. Report whether innovations were captured upon first receipt or after chronological reconstruction, and count each physical ID once when estimating coverage, NIS or serial correlation.

## Causal replay and numerical acceptance

History must permit restoration of the prior just before all aiding events at the oldest retained IMU epoch. Store the state, covariance and raw IMU inputs needed to reconstruct every later step with any revised bias. A cached bias-corrected input would apply a stale bias after an earlier correction. Group simultaneous delivered packets, deduplicate IDs, then replay once from the oldest changed epoch. At each epoch propagate exactly once, apply eligible events in deterministic sensor/ID order and overwrite all affected checkpoints. The clock, controller commands and detector latches already issued are external to this operation.

A valid reference at a fixed arrival cutoff rebuilds from the original prior, with the same IMU and exactly the admitted, unique packets available by that cutoff, sorted by acquisition time and tie-break key. The reference must exclude packets rejected at admission. Equality with a reference that admits arbitrarily old packets is expected only when every relevant packet falls inside the supported window. A bounded ID cache can forget IDs once their original epoch is irrevocably too old. Memory bounds require limits on per-epoch event cardinality as well as history duration. Synthetic arbitrary IDs at one epoch can otherwise grow a time-limited history without bound.

| Mechanism | Independent check |
| --- | --- |
| Frame and epoch conventions | Static tilted vehicle, analytic constant velocity, constant spin and rotating body-specific force. Compare relative rotation and confirm decreasing translation truncation error under step halving. |
| Transition and noise | Perturb each state and IMU component through the complete nonlinear step. Difference in the right tangent at the output. At rest check powers of h, position/velocity covariance, positive definiteness and accumulated bias variance. |
| Aiding and reset | Difference all actual observation functions and the exact old-to-new attitude error map. A nonzero multi-axis correction exposes the reset sign. |
| Independence | Run the real inertial route twice with bit-identical packets and substantially different nominal wrench. Compare all nominal components and covariances. |
| Replay | Test the arrival cutoff both before and after a delayed packet, tie permutations, duplicates across arrivals, simultaneous late aids, first/last retained epoch, out-of-history event, multiple buffer wraps, outages and repeated relinearization. |
| Closed-loop interface | Compare common-coordinate covariance with finite differences, verify controller body rates, and check that published outputs are immutable across replay. |


## Source inspection and correction record

The independent derivation above preceded inspection of the inertial navigation implementation. The implementation selects one right-end IMU sample per interval and holds it in the body frame. For duration h it advances the orientation by the exact constant-rate increment, rotates the held force using the midpoint orientation, then uses constant midpoint acceleration for the position and velocity updates. One endpoint sample approximates the underlying time-varying signal to first order during changing inputs. For constant measured body rates and forces, the midpoint approximation has global second-order translation error. This discretization choice makes both error sources testable on independent trajectories. [ESKF propagation](../../src/navigation/stage_c_eskf.m)

I reviewed the mapping of the initial covariance, the midpoint attitude sensitivity in translation, the rotation-adjoint and bias blocks in the transition, the three aiding Jacobians, Joseph form, right injection and covariance reset. The implementation agrees with the right-local derivation. The legacy adapter reconstructs ZYX attitude, body velocity, de-biased gyro and the two bias vectors from the estimator and current gyroscope sample. It introduces no external heading. At the ZYX singularity an Euler representation is nonunique. The simulated trajectory stays away from this singularity. [ESKF](../../src/navigation/stage_c_eskf.m) · [Controller adapter](../../src/navigation/stage_c_adapter.m)

**Corrected process-noise finding, moderate severity.** The first implementation injected the bias walk only into the terminal bias block. This omitted the correlated perturbation in navigation when the right-end sample already contains the new bias. The corrected code adds the outer product of the complete last six state-transition columns multiplied by the bias-walk standard deviations and sqrt(h). At level rest with only unit forward accelerometer walk intensity and no sample noise, the full 15×15 reference is h u uᵀ with nonzero entries u(1)=−h²/2, u(4)=−h and u(10)=1. This check distinguishes the corrected model even with zero true navigation error. [Bias generation](../../src/navigation/sensor_sim.m) · [Discrete noise](../../src/navigation/stage_c_eskf.m)

The numerical validation includes the finite-difference transition, measurement and reset checks and includes a test for the full shared-increment covariance. The scientific auditor should inspect the test output, packet-admission boundary and chronological reference, stress retained-history memory and reconcile experimental scores to run records before assessing the navigation or tracking claims. Source review alone cannot establish those claims.

**Independent numerical checks on corrected code.** I ran base MATLAB R2025b Update 4 in single-thread mode with a synthetic zero legacy prior mean, unit standard deviations, g=9.81, zero sample noise and only unit forward accelerometer walk intensity. At h=0.01 s the synthetic stationary sample produced exactly zero position and velocity. The Frobenius difference between Q and the shared-increment reference above was 1.73×10⁻¹⁸. For a one-second coordinated inertial test with measured specific force (1,0,−g) and angular rate (0,0,0.8), the analytic horizontal velocity is (sin(ωt),1−cos(ωt))/ω and position is (1−cos(ωt),ωt−sin(ωt))/ω². At h=0.02 s the position and velocity error norms were 2.579×10⁻⁵ m and 1.038×10⁻⁵ m/s. At h=0.01 s they were 6.45×10⁻⁶ m and 2.60×10⁻⁶ m/s. Both error ratios rounded to 4.0000. The synthetic inputs require no development or holdout seeds.
