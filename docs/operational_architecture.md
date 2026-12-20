# Feedback control architecture

The simulated vehicle follows a 40 s helical trajectory. The controller receives estimates of position, attitude and body velocity from the navigation estimator and requests a body-frame wrench (three forces and three moments). The allocator converts this request into commands for eight fixed thrusters. Their produced thrust moves the vehicle, and the next sensor measurements close the feedback loop.

```mermaid
flowchart LR
    Ref[Reference trajectory] --> Ctrl[Cascaded PI controller]
    Ctrl -->|Desired wrench| Alloc[Constrained thrust allocation]
    Alloc -->|Thrust commands| Thr[Thruster dynamics]
    Thr -->|Produced wrench| Plant[6-DOF vehicle dynamics]
    Plant -->|Vehicle response| Sensors[IMU, DVL, depth, USBL]
    Sensors --> Nav[ESKF with acquisition-time replay]
    Nav -->|Estimated state| Ctrl
    Alloc -->|Allocation wrench error| Ctrl
    Alloc -->|Command history| Model[Nominal shaft model]
    Model --> Obs["Fault diagnosis (monitoring only)"]
    Nav --> Obs
    Sensors -->|IMU| Obs
```

The vehicle is integrated at 200 Hz. Navigation and IMU measurements run at 100 Hz, while the controller and allocator run at 50 Hz. DVL, depth and USBL measurements are acquired at 20 Hz, 10 Hz and 2 Hz respectively.

## Feedback components

| Component | Function and implementation |
|---|---|
| Vehicle and thrusters | [auv_dynamics.m](../src/dynamics/auv_dynamics.m) models rigid-body and added-mass dynamics, hydrodynamic drag and restoring forces. [thruster_model.m](../src/dynamics/thruster_model.m) represents lag, rate limits and thrust degradation. |
| Sensors | [sensor_sim.m](../src/navigation/sensor_sim.m) produces noisy inertial, DVL, depth and USBL measurements. Transport models can delay and drop aiding packets. |
| State estimator | [eskf.m](../src/navigation/eskf.m) propagates the inertial navigation state and its 15-dimensional error covariance. [replay.m](../src/navigation/replay.m) admits observations within a 0.70 s history, applies them at acquisition time and recomputes the intervening navigation steps. |
| Controller | [fault_tolerant_ctrl.m](../src/control/fault_tolerant_ctrl.m) converts pose and velocity errors to a requested wrench, including nominal dynamics compensation. [integral_control.m](../src/control/integral_control.m) adds bounded integral action on the body-velocity error. |
| Thrust allocation | [thrust_allocator.m](../src/control/thrust_allocator.m) distributes the requested wrench among eight thrusters with magnitude and slew constraints, using nominal effectiveness. The previous requested-minus-allocated wrench feeds the controller's anti-windup calculation. |
| Fault monitoring | [fault_observer.m](../src/control/fault_observer.m) estimates thruster effectiveness from the measured IMU, estimated state and nominal command-driven actuator model. The detector monitors thruster health without influencing thrust allocation, navigation or PI control. |

The controller operates on estimates and references. [simulate_case.m](../src/simulation/simulate_case.m) confines true plant state and imposed fault conditions to simulation, sensor generation and numerical scoring in the final configuration. The separate comparison configurations include truth-feedback and actuator-wrench oracle experiments for analysing residual tracking error.

## Navigation and control details

The ESKF uses NED position and velocity, a scalar-first Hamilton quaternion and IMU bias states. Its attitude error is defined in local body coordinates. Propagation uses the endpoint IMU sample across the preceding interval, and aiding corrections use Joseph covariance updates and a local error reset. Acquisition-time fusion rejects packets older than the retained window. Each sensor supplies at most one observation per acquisition epoch in the simulated transport model.

The replay interface uses `('init',p,mode,maxAge_s)` to initialise and `('step',ctx,packet,events,p)` for subsequent updates. Arrival-time fusion and the timing instrumentation variants are available for controlled comparisons.

The integral controller uses a two-second integral time, a 0.25 s allocation back-calculation time constant and a 0.6 scaled norm limit. The selected proportional gains, geometry and actuator constraints are shared with the replay-only controller.

[Marine dynamics and allocation equations](mathematical_model.md) · [Navigation derivation and verification](verification/mathematical_audit.md) · [Integral control and disturbance observer equations](reports/stage_e_math.md) · [Simulation timing and diagnostic model](system_architecture.md) · [System configuration](configuration.md)
