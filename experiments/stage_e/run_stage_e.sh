#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
phase=${1:?Use gate, development, refinement or confirmation.}
case "$phase" in gate|development|refinement|confirmation) ;; *) exit 2 ;; esac
root=results/stage_e
mkdir -p "$root/$phase" "$root/logs"
exec 9>"/tmp/auv-control-stage-e-$phase.lock"
flock -n 9 || exit 0
logs=$(mktemp -d "$root/logs/${phase}_XXXXXX")
pids=()
for shard in {1..6}; do
    matlab -singleCompThread -batch "addpath('src'); setup_paths; run_stage_e('$phase',$shard,6)" > "$logs/$shard.log" 2>&1 &
    pids+=("$!")
done
status=0
for pid in "${pids[@]}"; do wait "$pid" || status=1; done
exit "$status"
