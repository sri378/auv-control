#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
root=results/stage_d
out="$root/comparison_execution"
mkdir -p "$out"
exec 9>/tmp/auv-control-stage-d-detector.lock
flock -n 9 || exit 0
matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('tests'); stage_d_shadow_validation" > "$out/validation.log" 2>&1
while (( $(find "$root/mechanisms" -maxdepth 1 -name '*.csv' | wc -l) < 234 )); do sleep 4; done
pids=()
for part in {1..6}; do
    matlab -singleCompThread -batch "addpath('src'); setup_paths; run_stage_d_detector($part,6)" > "$out/shard_$part.log" 2>&1 &
    pids+=("$!")
done
status=0
for pid in "${pids[@]}"; do wait "$pid" || status=1; done
exit "$status"
