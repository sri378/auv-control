# Reproducibility

## Requirements

Use licensed MATLAB R2025b Update 4 (base MATLAB), Python 3 and a WebGL-capable browser. NumPy and Matplotlib are required for figures, SciPy for reading MATLAB histories, and Bash on Linux for the experiment launchers. The browser tests use Chrome and websocket-client.

## Running and validating the simulation

From the repository root:

```sh
matlab -singleCompThread -batch "run_all"
matlab -singleCompThread -batch "run_tests"
matlab -singleCompThread -batch "run_all('evaluation')"
python3 -B tools/validate.py
python3 -m http.server 8765 --bind 127.0.0.1 --directory demo
```

The default simulation returns 8,001 samples and approximately 0.0562 m post-onset position RMSE. The regression suite checks dynamics, allocation, navigation, control and equivalence against the included numerical reference fixtures. Evaluation mode lists the planned jobs. Open http://127.0.0.1:8765/ for recorded playback. See the [quickstart](quickstart.md) and [browser tests](#recorded-missions-and-browser-tests).

## Inspecting experimental results

- [Final evaluation protocol](protocols/evaluation_manifest.md) and [results](../results/evaluation/analysis/) contain 1,200 missions, paired comparisons and acceptance outcomes.
- [Sensitivity protocol](protocols/sensitivity_manifest.md) and [results](../results/sensitivity/) contain 340 noise and delay cases.
- [Scientific figures](../figures/) and [experiment reports](reports/) document the findings and limitations.

The included CSV records preserve all individual outcomes. The full-rate holdout histories and untimed serial references are retained in the separate research archive. The browser includes eight recorded missions with metrics calculated at the original scoring rate.

## Reproducing the experiments

Regenerate the sensitivity tables and figures or render the holdout figures from the included results in a separate working copy:

```sh
python3 -B experiments/sensitivity/analyze_sensitivity.py
python3 -B experiments/sensitivity/plot_sensitivity.py
python3 -B experiments/evaluation/figures.py
```

To generate new simulations, reserve at least 7 GiB for the holdout histories. In a scratch copy, move the existing outcomes aside before launching the original schedule. Run the serial timing supplement after the parallel simulations finish.

```sh
scratch=$(mktemp -d)
cp -a . "$scratch/checkout"
mkdir "$scratch/reference" "$scratch/sensitivity-reference"
cd "$scratch/checkout"
mv results/evaluation/{runs,overruns,tapes,serial,analysis,execution_status.csv} "$scratch/reference/"
AUV_REPRODUCE_EVALUATION=1 bash experiments/evaluation/run_holdout.sh
bash experiments/evaluation/run_serial_timing.sh
python3 -B experiments/evaluation/aggregate.py --workers 8
python3 -B experiments/evaluation/figures.py

mv results/sensitivity/{runs,overruns} "$scratch/sensitivity-reference/"
bash experiments/sensitivity/run_sensitivity.sh
python3 -B experiments/sensitivity/analyze_sensitivity.py
python3 -B experiments/sensitivity/plot_sensitivity.py
```

Timing depends on the host. The recorded results remain the reference for the reported conclusions. Earlier experimental revisions and full provenance are available in the separate research archive.

## Recorded missions and browser tests

The eight recorded missions use the first scheduled holdout draw. See the [experiment assignments](../manifests/evaluation/jobs.csv) and the recorded source identifiers in Architecture details for exact provenance. Comparisons share the same random draw and scenario. Each exported display history is decimated from 8,001 plant ticks at 200 Hz to about 20 Hz, retains the sample immediately before an injected fault, and reports RMSE from the original plant ticks. The final Combined mission uses its recorded navigation tape for sensor events. Other missions reconstruct acquisition and arrival timestamps from accepted sensor ticks and the configured transport delays.

The exporter checks the allocation matrix, recorded full-rate metrics and sensor counts. The exported allocation matrix uses body-frame thrust directions and moments about the body origin, `[d; r × d]`, column by column. Rendering uses the proper coordinate rotation `[x, y, z] → [x, −z, y]` and attitude `Rz(yaw) Ry(pitch) Rx(roll)`. Mission force arrows represent signed produced thrust at 0.016 scene metres per newton. See the [viewer guide](../demo/README.md) for usage and model attribution.

### Export recorded missions

With NumPy, SciPy and the original raw MATLAB histories available, run from the repository root:

```sh
python3 -B demo/export_demo.py --scenario Transport --architecture replay
```

Omit the flags to export all eight recorded missions.

### Browser regression and media capture

Start the viewer in one terminal:

```sh
python3 -m http.server 8765 --bind 127.0.0.1 --directory demo
```

In a second terminal, launch Chrome with remote debugging:

```sh
google-chrome --headless --use-angle=swiftshader --enable-unsafe-swiftshader \
  --remote-debugging-port=9228 --user-data-dir=/tmp/auv-control-capture about:blank
```

With `websocket-client==1.8.0` available, run the browser checks from another terminal:

```sh
python3 -B demo/capture_demo.py
python3 -B demo/capture_demo.py --presentation
```

The tests cover playback, comparisons, event timing, signed thrust vectors, mounting positions, inspection controls and narrow screens. Use `--geometry` to refresh the geometry screenshots. Use `--record` with FFmpeg installed to regenerate the mission screenshot and README GIF. These media commands write into `demo/assets/`.
