# System architecture and simulation timing

The [feedback control architecture](operational_architecture.md) describes the final controller, with IMU-driven navigation, acquisition-time replay and constrained nominal-health allocation. The simulation integrates the thruster dynamics and six-degree-of-freedom vehicle response, generates measurements, estimates the state and computes the next wrench request. The detector monitors thruster health alongside the feedback loop.

## Final feedback loop

```mermaid
flowchart LR
    R[Reference trajectory] --> C[Cascaded PI]
    C -->|Desired wrench| A[Constrained allocation]
    A -->|Commands| V[Thrusters and vehicle dynamics]
    V --> S[IMU, DVL, depth, USBL]
    S --> E[Inertial ESKF and replay]
    E -->|Estimated state| C
    A -->|Allocation wrench error| C
```

The diagram below describes the earlier 18-state dynamics-driven EKF and the adaptive allocation policy evaluated in faulted baseline cases. It documents the earlier comparator so the feedback paths in those experiments are clear.

## Dynamics-driven comparison architecture

```mermaid
flowchart LR
    Ref[40 s reference] --> Ctrl[Cascaded pose and velocity feedback]
    Ctrl -->|Desired wrench| Alloc[Constrained allocation]
    Alloc -->|Thrust commands| Plant[Actuators and 6-DOF plant]
    Alloc -->|Thrust commands| Model[Nominal shaft model]
    Fault[Simulation fault schedule] --> Plant
    Plant --> Sensors[Multi-rate sensor samples]
    Sensors --> EKF[18-state EKF]
    Model --> EKF
    EKF --> Ctrl
    EKF --> Observer[Inverse-dynamics fault observer]
    Sensors -->|IMU| Observer
    Model --> Observer
    Observer -->|Estimated effectiveness in E| Alloc
    Plant -.->|Offline truth| Metrics[Metrics and figures]
    EKF -.-> Metrics
    Observer -.-> Metrics
```

## Simulation boundary and timing

`simulate_case.m` owns the true plant state, injected fault and sensor visibility. At every 5 ms tick it applies the current effectiveness, forms due measurements, updates navigation and observation on 100 Hz ticks, calculates a new command on 50 Hz ticks, then advances the actuator and vehicle states. The run logs estimate, bounds and other outputs at every tick. EKF consistency statistics use actual update ticks. Unsampled entries in the logs are zero and excluded by the sensor flags. Truth is used for offline metrics and plots. In the earlier comparator, the scheduled scenario selects standard or adaptive allocation. The final configuration uses nominal-health allocation in every scenario.

The observer receives the command-driven shaft estimate, estimated pose and velocity, estimated biases and the measured IMU packet. The estimated linear velocity includes bottom-track DVL information. The observer uses the same measured gyro series and the current filter state to calculate the residual. The observer runs in every scenario to score detections and false alarms. In the original A–E benchmark, adaptive allocation in scenario E uses its estimated effectiveness. The fault-aware dynamics-driven comparator also uses effectiveness in its subsequent wrench prediction. In the final inertial navigation configuration, the detector supplies diagnostic outputs independently of the state estimator and allocator. The current model is fixed across scenarios.

## Fault residual and identifiability

Inverse dynamics estimates the observed wrench as `M[ν̇_est] + τ_b(x̂)`. Specific force is corrected for estimated accelerometer bias, gravity and body-frame angular transport. Differencing successive bias-corrected gyro samples estimates angular acceleration. Estimated state and nominal shaft thrust supply the remaining dynamics terms. The residual is `B s_model − τ_observed`. Under a multiplicative fault and accurate modelling it is approximately `B diag(s_model)(1−α)`.

The filter applies a 0.14 s first-order time constant to the residual and both sides of the regression. Six wrench scales [9,9,10] N and [2,3,4] N·m account for channel magnitudes. A 2.4 s ring buffer updates the regression every 0.10 s after startup. Removing the per-axis window mean absorbs approximately constant force offsets from model mismatch. The full regression solves a ridge problem with coefficient 0.03 and clamps its diagnostic estimates to [0,1]. Its minimum scaled singular value must reach 0.23 for online isolation. This test asks whether time-varying thrust has supplied enough information for all eight columns over the window. Instantaneous geometry has rank six and two null modes.

The observer tests eight one-thruster hypotheses. A column must have at least 0.7 scaled RMS excitation. The fitted loss is bounded to [0,1] and must reach 0.23. The leading square-root reduction in residual energy must exceed 0.15 in scaled wrench units and lead the runner-up by at least 0.07. Three consecutive qualified decisions for the same thruster latch a fault. Subsequent qualified estimates for that thruster blend into the applied health with gain 0.32 per decision. When evidence is ambiguous, the observer leaves the active estimate unchanged. The detector assumes a persistent single fault. It can miss weakly excited faults, select the wrong candidate in noisy conditions or give a biased effectiveness estimate. Its singular value threshold checks excitation without yielding a statistical guarantee. Full-rank LS diagnostics are logged even when the single-fault gate defers a decision.

## Benchmark metrics and outputs

| Output | Interpretation |
|---|---|
| `benchmark_metrics.csv` and `benchmark_logs.mat` | Five matched demonstration cases and their full time histories |
| `geometry_metrics.csv` | Nominal and each fully disabled single-thruster geometry, with static isolated-axis wrench limits |
| `smoke_runs.csv` | Five development seeds, all five scenarios |
| `monte_carlo_runs.csv` and `monte_carlo_summary.csv` | Each final run plus mean, sample SD, median, extrema and denominator |
| `monte_carlo_paired.csv` and `monte_carlo_paired_summary.csv` | D minus E for every matched seed. Positive differences favour E. |
| `secondary_fault_runs.csv` and `secondary_fault_summary.csv` | Matched D/E severity and location tests |
| `*_execution.log` | MATLAB command-line simulation output |

Vector tracking RMSE is the root mean square of the NED error norm. Estimation RMSE compares filter estimates with simulated truth. All cases use a common post-15 s time window. In healthy cases it serves as the reference interval. Attitude RMSE is the norm of the wrapped Euler angle errors in degrees. Detection delay is based on the first post-injection alarm. Detection and correct-isolation rates use all planned injected runs as the denominator. In both healthy and faulted cases, false alarms are proportions of completed runs with an alarm while the vehicle is still healthy. With a latched detector a false alarm can also prevent a later correct isolation. The CSV uses −1 for inapplicable values and uncomputed metrics. Failed runs retain a row and a failure reason. Paired improvement is computed on completed pairs, with all scheduled seeds retained in the output.

Saturation is the fraction of thruster-command samples at static bounds. The logged achieved force and moment errors compare the desired wrench with actual produced wrench, so they include lag, model error, constraints and loss. The separate infeasibility fraction measures allocation residual under the estimated effectiveness and current command bounds. Control effort integrates absolute produced thrust. Its squared-thrust proxy integrates thrust squared in N²·s. This simulation does not measure motor electrical consumption.

## Earlier fault-aware benchmark implementation

`config.m` contains nominal parameters for online modules. `plant_config.m` creates a separate model for the simulator, and `performance_case.m` applies condition-specific current, hydrodynamic and actuator changes to that model alone. The plant row and sensor-generation path retain the scenario schedule. The actuator estimator shares only command history, nominal parameters and previously estimated effectiveness. In the fault-aware comparison, a newly identified fault may affect allocation at the same control tick and the EKF at the next IMU update.

`run_performance.m` contains the original-versus-optimised benchmark, controller variants, component ablations and 30-seed evaluation design. `summarize_performance.m` retains raw rows and derives grouped statistics, pairs and figures. D is the prespecified representative for independent primary detection statistics because faulted cases can share their pre-detection history. Variable-fault runs report the actual integration-tick onset and an onset-relative metric. Healthy runs report a common reference-window start and leave the fault onset inapplicable.
