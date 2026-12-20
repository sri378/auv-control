# Operational architecture

```mermaid
flowchart LR
    ref[Helical reference] --> pi[Cascaded PI]
    pi --> alloc[Constrained nominal allocation]
    alloc --> plant[Eight-thruster vehicle plant]
    plant --> sensor[IMU, DVL, depth, USBL]
    sensor --> nav[ESKF with acquisition-time replay]
    nav --> pi
    nav --> obs["Fault diagnosis (monitoring only)"]
    sensor --> obs
    alloc --> obs
```

Plant truth is inside simulate_case. It produces the simulated sensor suite, including delayed or lost DVL, depth and USBL packets when selected by the plant scenario. The ESKF accepts its prior and sensor calibration, the IMU increment and delivered aiding. Controller inputs are the estimated state, the reference, and the previous nominal allocation residual for integral back-calculation. The nominal actuator model drives the fault detector. The detector monitors thruster health without influencing thrust allocation. Its predictions also have no influence on navigation or PI control. Offline truth and disturbance-oracle modes remain in the historical harness and are unavailable from final_case or run_all. [Plant and vehicle model](mathematical_model.md) · [Stage C mathematical audit](verification/mathematical_audit.md) · [Stage E controller equations](reports/stage_e_math.md)

## Operational names

- `eskf.m` is the actuator-independent NED ESKF. Initialization converts the legacy prior into local error coordinates. The right-local attitude convention uses a scalar-first Hamilton quaternion. Prediction uses the endpoint IMU sample across the preceding interval. Aiding updates use an error-state correction, Joseph covariance and reset Jacobian.
- `replay.m` provides bounded acquisition-time fusion. Each stream has at most one observation per acquisition epoch, on the IMU grid. Packets older than the retained window are rejected. The nominal window is 0.70 s. With one common navigation parameter struct, initialization accepts `('init',p,mode,maxAge_s)` and subsequent calls accept `('step',ctx,packet,events,p)`. The causal arrival-time comparator, timing-only modes and old identifiers remain available for experiment reproduction.
- `integral_control.m` adds the bounded inner body-wrench integral. Stage E chose a two-second integral time, a 0.25 s allocator back-calculation constant, and a 0.6 scaled norm limit. Geometry, the physical actuator map, constraints and prior proportional gains retain the Stage E values.

The compatibility functions forward to the operational implementations. Earlier experimental configurations remain available for comparison. [Reproducibility](reproducibility.md)
