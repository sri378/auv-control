# AUV Control

A MATLAB simulation of navigation and control for an eight-thruster autonomous underwater vehicle (AUV), developed to study trajectory tracking under actuator degradation, hydrodynamic uncertainty and delayed sensor measurements.

The simulation implements nonlinear six-degree-of-freedom marine craft dynamics, inertial state estimation and constrained thrust allocation using base MATLAB, without Simulink or additional toolboxes.

[Technical report](docs/technical_report.pdf)

![AUV mission replay](demo/assets/mission_replay.gif)

## Implementation

- Nonlinear 6-DOF dynamics based on Fossen's marine craft model.
- Eight fixed thrusters with horizontal and vertical allocation.
- IMU-driven error-state Kalman filter (ESKF).
- IMU propagation with asynchronous DVL, depth and USBL aiding.
- Acquisition-time replay for delayed measurements.
- Cascaded PI control and constrained thrust allocation.
- Thruster health monitoring independent of the controller.
- Interactive 3D visualisation using Three.js.

The reference mission is a 40-second helical descent under thruster degradation, ocean currents and uncertain vehicle dynamics.

[Feedback control architecture](docs/operational_architecture.md) · [Mathematical model](docs/mathematical_model.md)

## Results

The final evaluation comprised 1,200 simulations across eight operating conditions using independent test draws, followed by 340 additional simulations examining sensor noise and measurement delays.

Mean position tracking RMSE remained below 8 cm across all eight final evaluation scenarios over the 15–40 s evaluation interval.

| Comparison | Before | After |
|---|---:|---:|
| Delayed measurements — acquisition-time replay | 28.85 cm | 6.19 cm |
| Fault with actuator mismatch — integral control | 12.94 cm | 6.83 cm |
| Combined uncertainty — complete system comparison | 27.53 cm | 7.77 cm |

The replay and integral-control comparisons isolate individual design changes. The combined comparison evaluates the complete earlier and final architectures.

Under delayed and dropped measurements, acquisition-time replay reduced mean tracking RMSE by 22.66 cm (95% paired bootstrap confidence interval: 21.42–23.86 cm).

Replay remained effective at tested USBL delays up to the configured 700 ms measurement-age limit. Doubling the actual sensor-noise standard deviation while keeping filter assumptions fixed increased full-mission tracking RMSE from 7.27 cm to 12.01 cm.

![Paired tracking RMSE differences across final evaluation scenarios](figures/evaluation/01_tracking_contrasts.png)

[Experimental results](docs/reports/holdout_report.md) · [Sensitivity analysis](docs/reports/sensitivity_report.md)

## Running the simulation

Tested with MATLAB R2025b Update 4. No additional MATLAB toolboxes are required.

From the repository root:

```bash
matlab -singleCompThread -batch "run_all"
```

Run the numerical tests:

```bash
matlab -singleCompThread -batch "run_tests"
```

See the [quickstart guide](docs/quickstart.md) for scenario selection, plotting and inspecting simulation outputs.

## Visualisation

The browser viewer displays recorded trajectories, vehicle orientation, individual thruster forces, tracking error and sensor events.

```bash
python3 -m http.server 8765 --bind 127.0.0.1 --directory demo
```

Open http://127.0.0.1:8765 in a WebGL-capable browser.

The viewer includes healthy operation, delayed measurements and combined model uncertainty. MATLAB is not required for replay.

The representative vehicle model uses the same eight thruster mounting positions and directions as the simulation. [Viewer guide](demo/README.md)

## Repository structure

```text
auv-control/
├── src/
│   ├── configuration/
│   ├── control/
│   ├── dynamics/
│   ├── math/
│   ├── navigation/
│   ├── simulation/
│   └── visualisation/
├── experiments/
├── results/
├── figures/
├── manifests/
├── demo/
├── docs/
├── tests/
├── tools/
├── run_all.m
└── run_tests.m
```

## Documentation

- [Technical report](docs/technical_report.pdf)
- [Mathematical model](docs/mathematical_model.md)
- [Feedback control architecture](docs/operational_architecture.md)
- [Reproducibility](docs/reproducibility.md)

## References

- Fossen, T. I. (2021). Handbook of Marine Craft Hydrodynamics and Motion Control, 2nd ed., Wiley.
- [Fossen's marine craft model](https://www.fossen.biz/html/marineCraftModel.html)
- [Three.js](https://github.com/mrdoob/three.js)

## Author

Srinidhi Dwarakanathan
SRM Institute of Science and Technology

[Citation and contributor attribution](CITATION.cff)

## Licence

[MIT](LICENSE)
