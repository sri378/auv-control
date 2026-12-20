# AUV Control quickstart

The simulator models an underwater vehicle following a 40-second helical descent. Sensors provide noisy readings of motion, depth and position. The navigation filter estimates where the vehicle is, the controller compares that estimate with the reference, and the allocator distributes the requested forces and moments across eight thrusters. Those forces move the simulated vehicle, closing the loop. The final system processes delayed aiding at its acquisition time and uses bounded integral action to reduce persistent tracking error. [Architecture](operational_architecture.md)

## Replay a saved mission

No MATLAB is needed. From the repository root, run:

```sh
python3 -m http.server 8765 --bind 127.0.0.1 --directory demo
```

Open `http://127.0.0.1:8765/`. Select Healthy, Transport or Combined, then choose the architecture to play and optionally another to overlay. Each comparison uses seed 9201. Mission metrics identify the full 0–40 s and post-boundary 15–40 s scoring windows. The means and confidence intervals across all 30 holdout seeds are in the [holdout report](reports/holdout_report.md).

Healthy has no injected fault or extra transmission delay. Transport adds delayed and dropped navigation packets. Combined also adds hydrodynamic, actuator and current mismatch and injects a 70% loss of T2 effectiveness at 15 s. In the recorded Combined final mission, the detector incorrectly flagged T6 at 2.60 s, a false alarm before fault onset. The detector monitors thruster health without influencing thrust allocation. Its predictions also have no influence on navigation. [Replay and vehicle geometry](../demo/README.md)

## Run a fresh simulation

Use a licensed local MATLAB installation for the terminal commands below. Viewers can use the browser replay without a license. Install MATLAB through MathWorks or check whether your institution provides access. MATLAB Online is an alternative for running the MATLAB commands interactively after making the files available there. The commands below were tested on local MATLAB R2025b Update 4. [Install MATLAB](https://www.mathworks.com/help/install/ug/install-products-with-internet-connection.html) · [MATLAB Online](https://www.mathworks.com/products/matlab-online.html)

From the repository root, check MATLAB and run the default development example:

```sh
matlab -singleCompThread -batch "disp(version)"
matlab -singleCompThread -batch "log=run_all; whos log"
```

`run_all` uses FaultActuator and development seed 750201. It prints post-onset position RMSE and returns a history struct. To select another scenario, use the configuration factory:

```sh
matlab -singleCompThread -batch "addpath('src'); setup_paths; [c,sc,p,m,e]=final_case('Transport'); log=simulate_case(c,sc,750201,p,false,m,e); metrics=stage_e_metrics(log,c); disp(metrics.PositionRMSE_m)"
```

Supported `final_case` names are `Healthy`, `FaultOnly`, `HealthyActuator`, `FaultActuator`, `Hydro`, `Current`, `Transport` and `Combined`. In an interactive MATLAB session, run the expressions inside the quotes. Inspect `log.time`, `log.truth(1:3,:)`, `log.estimate(1:3,:)`, `log.command`, `log.produced` and `metrics`. Positions use North–East–Down (NED) in metres.

To make an image from the Transport example, run the following in the MATLAB prompt after creating `log`:

```matlab
f = figure('Visible','off');
plot3(log.reference(2,:),log.reference(1,:),log.reference(3,:),'--', ...
      log.truth(2,:),log.truth(1,:),log.truth(3,:));
set(gca,'ZDir','reverse'); axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)'); zlabel('Depth (m)');
legend('Reference','Actual');
exportgraphics(f,fullfile(tempdir,'auv_trajectory.png'));
```

Run existing validation and inspect the read-only evaluation ledger:

```sh
matlab -singleCompThread -batch "run_all('validation')"
matlab -singleCompThread -batch "run_all('evaluation')"
```

The regression suite uses the bundled historical MATLAB sources and [archived benchmark histories](../tests/fixtures/benchmark_logs.mat). Keep the archived MAT file for validation. The default simulation and browser replay use their own inputs. Evaluation mode lists the 1,200 planned jobs without launching them.

## Export or reproduce recorded evidence

If the local raw histories are available and Python has NumPy and SciPy, export one mission with:

```sh
python3 -B demo/export_demo.py --scenario Transport --architecture replay
```

The exporter verifies the recorded full-rate metrics, then writes portable display data. Browser visitors can use the included files without exporting. See [reproducibility](reproducibility.md) for source provenance, validation commands and storage requirements.
