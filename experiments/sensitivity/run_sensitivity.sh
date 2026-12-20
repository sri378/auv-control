#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
out=results/sensitivity
mkdir -p "$out"/{runs,overruns,logs}
exec 9>"$out/logs/.lock"
flock -n 9 || { echo 'A sensitivity launcher is already active.' >&2; exit 1; }
stamp="$(date -u +%Y%m%dT%H%M%SZ)"
session="$out/logs/$stamp"
mkdir "$session"
printf '%s\n' "$$" > "$session/launcher.pid"
date -u +%FT%TZ > "$session/host.log"
uname -a >> "$session/host.log"
LC_ALL=C lscpu | rg '^Model name:|^CPU\(s\):' >> "$session/host.log"
matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('experiments/sensitivity'); sensitivity_worker(0,'$out')" > "$session/smoke.log" 2>&1
pids=()
for shard in 1 2 3 4; do
    matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('experiments/sensitivity'); sensitivity_worker($shard,'$out')" \
        > "$session/shard_$shard.log" 2>&1 &
    pids+=("$!")
    printf '%s\t%s\n' "$shard" "$!" >> "$session/workers.tsv"
done
status=0
for pid in "${pids[@]}"; do
    wait "$pid" || status=1
done
printf '%s status %s\n' "$(date -u +%FT%TZ)" "$status" >> "$session/host.log"
exit "$status"
