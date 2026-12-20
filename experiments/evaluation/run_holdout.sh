#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
if [[ "${AUV_REPRODUCE_EVALUATION:-}" != 1 ]]; then
    echo 'Set AUV_REPRODUCE_EVALUATION=1 in a separate scratch copy to run new jobs.' >&2
    exit 1
fi
mkdir -p results/evaluation/execution
command -v matlab >/dev/null

out=results/evaluation
mkdir -p "$out"/{runs,raw,overruns,tapes,execution}
exec 9>"$out/execution/parallel.lock"
flock -n 9 || { echo 'An evaluation launcher already holds the lock.' >&2; exit 1; }
session=$(mktemp -d "$out/execution/$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX")
{
    date -u +%FT%TZ
    printf 'MATLAB workers: 4, one computation thread each\n'
    uname -srm
    lscpu
    df -h "$out"
} > "$session/host.log"
printf 'Holdout logs: %s\n' "$session"
if [[ ! -f "$out/execution/public_smoke.log" ]]; then
    matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('experiments/evaluation'); holdout_shard(0,'$session')" \
        > "$session/public_smoke.log" 2>&1
fi

pids=()
interrupt() {
    trap - INT TERM
    for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
    wait || true
    date -u +%FT%TZ >> "$session/host.log"
    exit 130
}
trap interrupt INT TERM
for shard in {1..4}; do
    matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath('experiments/evaluation'); holdout_shard($shard,'$session')" \
        > "$session/shard_$shard.log" 2>&1 &
    pids+=("$!")
    printf '%d\t%d\n' "$shard" "$!" >> "$session/worker_pids.tsv"
done
status=0
for i in "${!pids[@]}"; do
    if ! wait "${pids[i]}"; then
        printf 'Shard %d interrupted or failed. See %s/shard_%d.log\n' "$((i+1))" "$session" "$((i+1))" >&2
        status=1
    fi
done
date -u +%FT%TZ >> "$session/host.log"
exit "$status"
