# System configuration

## Selected configuration

| Component | Selected configuration |
|---|---|
| Dynamics and propulsion | Fossen nonlinear rigid-body and added-mass dynamics, eight thrust channels and independent plant mismatch |
| Simulation and command clocks | 200 Hz plant, 100 Hz IMU and navigation, 50 Hz controller |
| Navigation | 15-state IMU-driven ESKF, acquisition-time aiding and 0.70 s replay window |
| Controller | Bounded cascade PI, two-second inner integral time, 0.25 s allocation back-calculation, scaled radial integral limit 0.6 |
| Allocation | Existing magnitude and command slew constraints with nominal health |
| Operational diagnosis | Zero identification probe, individual fault monitoring without control feedback |
| Experimental alternative | Disturbance observer with two tested poles |

`final_case` selects the bounded integral controller and replay navigation. `evaluation_case` constructs the matched comparison configurations. The selected controller uses estimated state feedback, nominal-health allocation and zero identification excitation. The simulation also supports explicit diagnostic truth-feedback and wrench-oracle comparisons and a tested disturbance observer. [Feedback control architecture](operational_architecture.md) · [Integral control and disturbance rejection results](reports/stage_e_report.md)

Use the regression suite described in [Reproducibility](reproducibility.md).
