# Interactive mission visualisation

Replay recorded MATLAB missions in the browser. Compare trajectories, tracking error, vehicle motion and thruster forces for Healthy, Transport and Combined conditions. Transport also supports comparison of the arrival-time and acquisition-time filters.

![AUV Control playing the final controller’s recorded Combined mission](assets/mission_replay.gif)

[Mission screenshot](assets/mission_preview.png) · [Top view](assets/geometry_top.png) · [Isometric view](assets/geometry_iso.png)

## Run locally

From the repository root:

```sh
python3 -m http.server 8765 --bind 127.0.0.1 --directory demo
```

Open http://127.0.0.1:8765/ in a WebGL-capable browser. No MATLAB installation or build tools are needed.

- **Mission:** select a scenario and playback architecture, then play or scrub the recorded mission. Enable Baseline to compare matched runs.
- **Vehicle:** inspect the eight thrusters, their mounting positions and force directions. True geometry preserves the simulated mounts, while schematic geometry separates components for inspection.
- **Architecture:** follow the navigation and control loop and explore the experimental findings.

## Reading the replay

The graph shows the instantaneous tracking error and RMSE over 0–40 s and 15–40 s. The initial position offset is 0.24 m in the displayed missions. These metrics describe individual runs.

Red marks actual thruster degradation. Amber identifies diagnostic predictions. In Combined, the final detector incorrectly flagged T6 at 2.60 s and Baseline incorrectly flagged T8 at 2.80 s. The actual fault is a 70% loss of T2 effectiveness at 15.00 s. The final detector monitors thruster health without influencing thrust allocation. Baseline can use its diagnostic prediction for allocation in the faulted mission.

The four horizontal thrusters contribute surge, sway and yaw, and the four vertical thrusters contribute heave, roll and pitch. The force arrows represent signed produced thrust during mission playback.

[Experimental results](../docs/reports/holdout_report.md) · [Vehicle geometry and mathematical model](../docs/mathematical_model.md) · [Reproducibility, export and browser tests](../docs/reproducibility.md#recorded-missions-and-browser-tests)

## Model and loader attribution

The thruster meshes were independently modelled using Blue Robotics’ published T200 dimensions and CAD as references. The manufacturer archive provided STEP and STL files without an explicit redistribution licence. The GLB contains original meshes, and the archive files are excluded from the repository. The angular chassis takes visual cues from the ITU team’s open-frame vehicles. [Blue Robotics T200](https://bluerobotics.com/store/thrusters/t100-t200-thrusters/t200-thruster-r2-rp/) · [ITU gallery](https://auv.itu.edu.tr/galleryEN.html)

The vendored GLTFLoader, BufferGeometryUtils, RoomEnvironment and wide-line modules come from Three.js r174. Their import paths resolve to the local modules. [Three.js MIT licence](vendor/three_license.txt)
