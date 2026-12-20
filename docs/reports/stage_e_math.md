# Integral control and disturbance observer derivation

The replay-based proportional controller uses a memoryless cascade. In the six-draw actuator compensation feasibility experiment, adding a bounded actuator-wrench oracle to velocity PI reduced post-onset position RMSE by 0.01442 m with true-state control under strong actuator mismatch and a fault. With estimated navigation the corresponding reduction was 0.00516 m. For the matched-actuator fault, the 0.00712 m true-state improvement fell below the predeclared 0.010 m practical-effect threshold. The 120 completed feasibility runs justified testing one causal observer in the strong-mismatch fault condition. The oracle result alone supplies no evidence of deployable performance. [Compensation feasibility protocol](../protocols/stage_e_gate_protocol.md) · [Feasibility results](stage_e_feasibility.md) · [Controller comparison protocol](../protocols/stage_e_comparison_protocol.md)

## Marine dynamics and available information

Let the position and Euler angles be in NED and ZYX convention. The body axes point forward, starboard and down. Use body-relative-to-inertial-frame velocity expressed in body axes, ordered as surge, sway, heave, roll rate, pitch rate and yaw rate. The rotation $R$ maps body to NED and $T$ maps body angular velocity to Euler rates. The six components of $\tau$ have units N, N, N, N·m, N·m, N·m, respectively. Define

$$M_0\dot\nu+b_0(x)=\tau_n+d,\qquad \tau_n=B f_n.$$

$M_0$ is the constant positive definite nominal rigid-body plus added-mass matrix. $b_0$ is the existing nominal bias wrench including rigid-body and added-mass Coriolis forces, relative-current drag, hydrostatics and the rotating-body current term. The eight nominal shaft forces $f_n$ already evolve from **issued commands**, nominal rate limits and nominal shaft lag. The disturbance estimate uses the command history and motion estimates. The observable quantity is the six-component *net* body wrench relative to this nominal model, conditional on sufficiently accurate motion and the assumed nominal model. A loss of thruster force, current, unmodeled drag or an IMU bias can generate comparable residuals. Sensor bias and model error can prevent unbiased estimation even at DC. A force hidden in the thruster map's null space produces no net rigid-body signal. [Dynamics](../../src/dynamics/auv_dynamics.m) · [Shaft and sensor signal chronology](../../src/simulation/simulate_case.m) · [Navigation adapter](../../src/navigation/stage_c_adapter.m)

Marine designs offer several precedents. Liu and coauthors estimate a lumped uncertainty that includes parameter error, disturbances and lost actuator effectiveness, then compensate it in a finite-time tracking law. Menges and Rasheed use nonlinear damping and motion estimates to recover a surface vessel's environmental wrench and explicitly study sampling and measurement noise. Chen and coauthors develop a disturbance observer that avoids acceleration measurements for mechanical systems. Here a constant *body-coordinate* mass matrix allows an elementary first-order momentum implementation. The cited convergence results have different controller and measurement assumptions. [Liu et al., 2022](https://www.mdpi.com/2077-1312/10/11/1624) · [Menges and Rasheed, 2022](https://arxiv.org/abs/2211.08360) · [Chen et al., 2000](https://eprints.gla.ac.uk/320/1/gawthropiee474.pdf)

## Fair baseline and local stability

Preserve the frozen feedforward acceleration, nominal bias and cascade gains. Let $e_p=p_r-\hat p$, $e_a=\operatorname{wrap}(a_r-\hat a)$ and define the existing body velocity error

$$e_\nu=\begin{bmatrix}R^T(v_r+K_p e_p)\\T^{-1}(\dot a_r+K_a e_a)\end{bmatrix}-\hat\nu.$$

Use a body wrench integral $J$ initialized to zero. The PI request is $\tau_0+J$, where $\tau_0$ is the entire previous controller. Ignoring allocation error and the radial bound, $\dot J=M_0 K_i e_\nu$. A constant body wrench memory is appropriate for a fixed thrust deficit in body axes. A constant earth-frame load rotates in this representation. $K_v$ has units s⁻¹ and $K_i=K_v/T_i$ has units s⁻², with $T_i=2$ s. The replay-controller gains $K_v=(2.61,2.61,2.88,3.69,3.69,3.42)$ s⁻¹, hence $K_i=(1.305,1.305,1.440,1.845,1.845,1.710)$ s⁻². Two seconds spans about five to seven inner velocity time constants. It is appreciably shorter than the 40 s circular mission and permits adaptation during a sustained fault. This is a physical design choice made before the paired controller comparison. [Original and inherited gains](../../src/configuration/performance_config.m) · [Reference](../../src/control/trajectory_generator.m)

For a scalar, decoupled local tracking linearization with constant reference and perfect velocity estimation, the error polynomial is

$$s^3+k_v s^2+(k_v k_p+k_i)s+k_i k_p.$$

$k_p$ here is the position or attitude gain for that axis. The cubic Routh condition is $k_v(k_vk_p+k_i)>k_i k_p$, which the six gains satisfy. Across axes the dominant poles range from −0.479 to −0.448 s⁻¹. Nonlinear rotations, uncertain actuator gains, lag, finite authority and delayed corrections lie outside this local argument.

The frozen update runs every $h=0.020$ s. Define the diagonal scale matrix $S=\operatorname{diag}(100,100,100,40,40,70)$ in N and N·m and the radial limiter $P(w)=w/\max(1,\|S^{-1}w\|_2/0.6)$. Let $r_{k-1}=\tau_{{\rm desired},k-1}-Bu_{k-1}$ be the previous allocation error. Starting at zero, for $k>0$ the control tick computes

$$J_k=P\!\left[J_{k-1}+h\left(M_0K_i e_{\nu,k}-r_{k-1}/T_{aw}\right)\right],\qquad T_{aw}=0.25\ {\rm s}.$$

The current velocity error and preceding allocation correction enter before forming the current request. Back-calculation runs every tick and includes tracking shortfall from static/slew constraints and the allocator's regularization. Its 0.25 s time constant is 12.5 control periods. This allows an accumulated wrench to unwind substantially faster than the two-second integral time. The PI and PI+DOB arms use this same update and zero probe. Each has a separate nominal allocation residual because each generates its own commands. [Integral implementation](../../src/control/stage_e_pi.m) · [Radial limit](../../src/control/stage_e_limit.m) · [Signal chronology](../../src/simulation/simulate_case.m)

## Six-axis disturbance observer

Define $p_b=M_0\nu$ in body coordinates, with units kg·m/s and kg·m²/s. Set $Q(s)=\omega_o/(s+\omega_o)$. From $\dot p_b=\tau_n-b_0+d$, the first-order estimate is $\hat d=Q(s)[\dot p_b+b_0-\tau_n]$. A derivative-free continuous realization uses

$$\hat d=z+\omega_o p_b,\qquad \dot z=-\omega_o(z+\omega_o p_b+\tau_n-b_0).$$

Initialize $z=-\omega_o p_b(0)$ for zero initial estimate. For the unrestricted linear filter with exact inputs, $\dot{\hat d}=\omega_o(d-\hat d)$. The magnitude of the error against a signal with bounded derivative is at most its initial magnitude times $e^{-\omega_o t}$ plus $\sup\|\dot d\|/\omega_o$. A fault step resets the transient. A negative extra surge force produces a negative estimate and a positive compensation request. The selected sampled version projects the stored estimate at every tick and applies its negative to the same PI controller. The linear convergence formula applies while projection is inactive.

For control epoch $t_k$ take the ESKF adapter's present body velocity $R_k^T\hat v^n_k$ and bias-corrected gyro $\omega_{m,k}-\hat b_{g,k}$. Use two consecutive adapter outputs as they were **delivered** at the controller ticks. Save the previous delivered endpoint and previous nominal bias wrench. The approximation with constant mean inverse-dynamics residual during each interval is

$$a=1-e^{-\omega_o h},\qquad \hat d_k=P\!\left[(1-a)\hat d_{k-1}
 +\frac{a}{h}M_0(\hat\nu_k-\hat\nu_{k-1})
 + a(\bar b_{0,k}-\bar\tau_{n,k})\right].$$

Here $\bar b_{0,k}=[b_0(\hat x_k)+b_0(\hat x_{k-1})]/2$. For the nominal shaft average, integrate the existing healthy command-driven shaft model over the just-completed hold. Each of its four 5 ms substeps contributes the trapezoidal mean of its two shaft endpoints to the interval average. Applying $B$ to this eight-vector gives $\bar\tau_{n,k}$. At $k=0$ initialize the six-component estimate to zero and store the delivered velocity and bias endpoints. The subtraction uses body-coordinate components at each measurement epoch. A rotation of the previous momentum into the new frame would introduce a transport term already represented in $b_0$. The scoring path independently applies the same bounded recurrence to true motion on the realized trajectory *after* the command is chosen. This reference measures departure from the similarly filtered true-motion correction. It differs from instantaneous unfiltered physical wrench uncertainty. [Online observer](../../src/control/stage_e_dob.m) · [Simulation and offline scorer](../../src/simulation/simulate_case.m)

Before projection, the sample update is exact for the held interval-average residual, with quadrature approximations to the physical continuous signal. The filter has six dynamic states, two cached six-component endpoints and a fixed eight-component shaft accumulator. The baseline already computes the nominal bias. The fixed pole is stable and radial projection bounds the stored estimate. Closed-loop stability also depends on actuator gain, lag, navigation error and saturation. In a scalar linearization, an effective shaft gain $g$ produces $(g-1)\tau_n$ in $d$. Around a unit command map, the inner compensation path has denominator $1+(g-1)Q(s)G_{\rm shaft}(s)$. A zero-DC-gain direction removes the DC margin. Accurate residual estimation cannot restore lost authority.

## Bandwidth and available authority

The frozen pole is $\omega_o=1/0.35=2.857$ rad/s (0.455 Hz, 90% response in 0.806 s). It reproduces the oracle filter time used in the successful feasibility comparison, giving that delay a direct experimental reference. Before the feasibility comparison, the mathematical investigation considered a slower nominal pole of 1.5 rad/s and bracketed 0.75–3.0 rad/s. Those frequencies provided an analytical trade-off and spectral bins. The primary closed-loop design uses one pole throughout. [Comparison protocol](../protocols/stage_e_comparison_protocol.md)

The trajectory has fundamental frequency 0.157 rad/s and attitude harmonics at 0.314 rad/s. The test currents vary at 0.110–0.196 rad/s. Replay-controller inner velocity gains are 2.61–3.69 s⁻¹. Nominal shaft lag is 0.075 s. In the strong offline plant the greatest linear lag before slew limiting is 0.153 s. At the selected pole that lag contributes 23.6° phase lag, plus 3.27° per entire 20 ms control interval. At 1.5 rad/s the corresponding angles are 12.9° and 1.72°. The magnitude of the unsaturated sampled transfer from momentum noise to estimated wrench at Nyquist is $2a/[h(2-a)]$, approximately $\omega_o$. Doubling the gain approximately doubles this high-frequency sensitivity. These component-level estimates support a finite bandwidth and do not certify a full-loop phase margin.

| Observer pole, rad/s | Discrete innovation weight $a$ | Direct effect of momentum correction $a/h$, s⁻¹ | 90% response, s |
|---:|---:|---:|---:|
| 0.75 | 0.01489 | 0.744 | 3.07 |
| 1.50 | 0.02955 | 1.478 | 1.54 |
| **2.857 (selected)** | **0.05554** | **2.777** | **0.806** |
| 3.00 | 0.05824 | 2.912 | 0.77 |

DVL aids at 20 Hz, pressure at 10 Hz and USBL at 2 Hz. The IMU operates at 100 Hz with per-sample accelerometer and gyro standard deviations 0.035 m/s² and 0.003 rad/s. Accelerometer noise enters the ESKF velocity propagation. Attitude errors rotate the velocity and leak gravity into inertial propagation. Gyro noise and bias estimates directly perturb the angular momentum increment. A replayed aiding packet can correct several preceding states and move the present velocity in one step. At the selected pole a motion-estimate correction of 0.02 m/s in surge gives about $2.777\times183\times0.02=10.2$ N instantaneous residual change before subsequent filter decay. A persistent gyro bias also enters the modeled Coriolis terms. In strong transport, aiding generation-to-arrival delays reach 0.12 s for DVL and 0.60 s for USBL. The controller sees a current IMU-driven estimate with intermittent corrections. Using 0.60 s as a fixed delay on the entire feedback path would misrepresent that timing. [Timing and replay](../../src/navigation/stage_c_replay.m) · [Transport](../../src/configuration/mismatch_spec.m)

An offline frequency check used only the four actuator-study mechanism traces from one development draw, all at 20 N probe. Sample $S^{-1}(\tau_{actual}-B f_n)$ every 20 ms from 15 through 40 s inclusive, multiply each axis by a Hann window and sum squared amplitudes of the one-sided DFT across the six axes, with DC retained. The tabulated entries are the fraction of total windowed spectral power below each angular frequency. The result describes the physical shaft discrepancy and includes its mean. It does not include hydrodynamic mismatch, excite independent frequencies, or measure actual closed-loop improvement.

| Archived physical condition | ≤0.75 rad/s | ≤1.5 rad/s | ≤3 rad/s |
|---|---:|---:|---:|
| Healthy matched | zero signal | zero signal | zero signal |
| Faulted matched | 78.7% | 79.1% | 79.8% |
| Healthy strong actuator mismatch | 93.5% | 94.2% | 96.1% |
| Faulted strong actuator mismatch | 96.3% | 96.7% | 97.5% |

Frequency resolution is about 0.25 rad/s and window leakage limits discrimination between the lowest bins. Across these same traces the largest observed one-control-tick change in $S^{-1}M_0(\hat\nu-\nu)$ was 0.01481 s in Euclidean norm. At the selected pole its direct effect on a pre-projection update is at most 0.0412 normalized wrench units on these histories (0.0219 at 1.5 rad/s). This calculation isolates one momentum-increment contribution. Bias-wrench estimation error and the previous filter state also enter the update. Archived development trajectories (research archive)

The total desired wrench is $\tau_0+J_k-\hat d_k$. The integral and DOB states have **separate** scaled radius-0.6 limits, so the sum of the two supplemental demands can reach radius 1.2. Only the constrained allocation issues thrust. At each tick $Bu_k$ is a feasible nominal commanded wrench in $\{Bu:\ell_k\le u\le h_k\}$, where the box combines static and slew limits. The desired wrench can fall outside that set, and regularization can leave a residual even inside it. The logged desired-minus-allocated and desired-minus-applied residuals quantify different limitations. True degraded next-hold authority remains unknown to the controller. Offline reachability calculations used true shaft state and actuator response and found that many held requests exceed one-step authority even when steady-state authority is ample. [Constrained allocator](../../src/control/thrust_allocator.m) · [Offline authority results](stage_e_feasibility.md)

## Parameter selection and data access

Before the compensation feasibility experiment, the initial specification used the two-second PI integral time, nominal shaft reference, common zero probe, and the same PI for the DOB arm. It initially suggested a slower 1.5 rad/s DOB pole. The feasibility comparison used the 0.35 s oracle time constant. After the feasibility comparison and before the observer comparison, the specification adopted that 0.35 s time for the single observer. A source read of the nominal configuration unexpectedly displayed its trailing legacy final-seed declaration. No values from that declaration were copied, selected or run. Subsequent source inspection targeted only required fields. The spectral calculation read the existing actuator-study traces. No reserved trajectory or result was accessed.
