# Interactive mission visualisation

Replay recorded Healthy, Transport and Combined runs and overlay a matched architecture in the trajectory and position-error views. All eight portable histories use seed 9201, the first scheduled seed. The selected playback controls the 3D pose, arrows and telemetry. The overlay supplies its actual path and tracking error. Transport also offers an arrival-time versus acquisition-time comparison. The Mission tab explains the selected conditions and follows the recorded events while you play or scrub. Open Vehicle to inspect the thrusters, or Architecture to trace the feedback loop and see the study findings.

![AUV Control playing the final controller’s recorded Combined mission](assets/mission_replay.gif)

[Full-size screenshot](assets/mission_preview.png) · [Top view](assets/geometry_top.png) · [Isometric view](assets/geometry_iso.png) · [Beginner quickstart](../docs/quickstart.md)

## Run locally

From the repository root:

```sh
python3 -m http.server 8765 --bind 127.0.0.1 --directory demo
```

Open `http://127.0.0.1:8765/` in a WebGL-capable browser. Select **Play mission** to replay the final controller from the start. Choose **Baseline** in Comparison to overlay the matched run. The page uses static files, native canvas and local Three.js 0.174.0 modules with their [MIT license](vendor/three_license.txt). No browser add-ons or build tools are required. [Three.js r174](https://github.com/mrdoob/three.js/tree/r174)

## Read the displays

The chart and metrics compare individual runs. They show instantaneous tracking error, full-mission position RMSE and the 15–40 s scoring window. The latter is called post-fault only for Combined. The initial 0.24 m offset comes from the seeded starting position of the simulated plant and is shared across these records. The timeline labels actual faults and names the system and thruster for each prediction. Open Architecture details for seed, run IDs and source information. Events ahead of the cursor are marked upcoming. After the cursor passes an event, red identifies an actual fault and amber identifies a diagnostic prediction. In Combined, fault diagnosis incorrectly flagged T6 at 2.60 s in the final run and T8 at 2.80 s in Baseline. Both are false alarms before the actual 70% T2 thrust loss at 15.00 s. Click a marker or focus it and press Enter to seek to its exact recorded time. Historical playback uses its historical detector and adaptive allocation policy in the faulted case. In the other displayed architectures, the detector monitors thruster health without influencing thrust allocation.

The export includes NED positions, Euler angles, body velocity, command, produced thrust, health, tracking and estimation errors, and event times. It samples 8,001 ticks at about 20 Hz for display and preserves the sample immediately before the injected fault. Metrics use the original plant ticks. The captured Combined final navigation tape supplies its sensor events. For the other missions the exporter verifies the accepted sensor tick counts and reconstructs acquisition/arrival timestamps using the frozen transport delays. [Job ledger](../manifests/evaluation/jobs.csv) · [Reproducibility](../docs/reproducibility.md)

## Inspect the thrusters

The geometry table uses the body-frame mounting position and positive unit force direction, with azimuth measured from forward toward starboard and depression positive downward. T1–T4 have fixed azimuths −45°, +45°, +45° and −45°. Their shared forward components and alternating lateral components contribute surge and sway. Their lever arms produce yaw. T5–T8 point down at +90° depression. Their lateral and longitudinal lever arms contribute roll and pitch, and their summed vertical thrust contributes heave. These are fixed axes. Both thrust signs are supported, and a negative force points opposite the listed direction.

The exported 6×8 matrix is `[d; r × d]` column-by-column. Its row order is surge, sway, heave, roll, pitch, yaw. The exporter verifies the matrix against the recorded configuration and checks that the identical cross product holds after transforming axes. The viewer uses the same proper rotation `[x, y, z] → [x, −z, y]` in the body model and `[north, east, down] → [north, −down, east]` in the world. Attitude follows `Rz(yaw) Ry(pitch) Rx(roll)`. Thruster mounts and directions reflect the simulation. The integrated GLB uses the angular side-plate chassis. Its frame, hull, brackets, wiring and T200-style thrusters are representative visual geometry. The simulation uses the original actuator model. [Configuration](../src/configuration/config.m) · [Allocator](../src/control/thrust_allocator.m) · [Thruster model](../src/dynamics/thruster_model.m)

In Mission, optional arrows use signed, measured-in-simulation produced thrust at 0.016 scene metres per newton. Zero force draws no arrow. The actual degraded thruster turns red. Amber marks an incorrect latch separately from the actual fault. Geometry view switches to positive unit-direction arrows, independent of the playback time. Schematic layout offsets pods for visibility, hides the cable harness and uses dashed connectors back to the true mounts. True layout centers the same pods on the recorded mounting coordinates. Neither layout changes the force directions or the table. Hover over a numbered label for its geometry, or click a label or pod to keep that thruster selected.

## Model and loader attribution

The thruster meshes were independently modelled using Blue Robotics’ published T200 dimensions and CAD as references. The manufacturer archive provided STEP and STL files without an explicit redistribution licence. The GLB contains original meshes, and the archive files are excluded from the repository. The angular chassis takes visual cues from the ITU team’s open-frame vehicles. [Blue Robotics T200](https://bluerobotics.com/store/thrusters/t100-t200-thrusters/t200-thruster-r2-rp/) · [ITU gallery](https://auv.itu.edu.tr/galleryEN.html)

The vendored GLTFLoader, BufferGeometryUtils, RoomEnvironment and wide-line modules come from Three.js r174. Their import paths resolve to the local modules. [Three.js MIT licence](vendor/three_license.txt)

## Verify or capture

Export selected recorded data with NumPy and SciPy and the local raw archive:

```sh
python3 -B demo/export_demo.py --scenario Transport --architecture replay
```

Omit the flags to regenerate all eight files. With the local HTTP server running, use Chrome, `websocket-client==1.8.0` and:

```sh
google-chrome --headless --use-angle=swiftshader --enable-unsafe-swiftshader \
  --remote-debugging-port=9228 --user-data-dir=/tmp/auv-control-capture about:blank
python3 -B demo/capture_demo.py --geometry
```

Use `--presentation` to check only label layout, mounting positions and inspection. Omit `--geometry` for verification without screenshots. The browser tests cover the four inspection views, comparison selection, controls, signed vectors and event times. `--record` also needs FFmpeg and regenerates the mission animation.

## Experimental results

The [holdout report](../docs/reports/holdout_report.md), [holdout tables](../results/evaluation/analysis/) and separate [exploratory sensitivity study](../docs/reports/sensitivity_report.md) describe aggregate results.
