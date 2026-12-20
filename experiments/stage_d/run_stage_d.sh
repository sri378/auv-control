#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
matlab_bin=${MATLAB_BIN:-matlab}
command -v "$matlab_bin" >/dev/null

root=results/stage_d
mkdir -p "$root"/{execution,mechanisms,decisions,traces}
# Concurrent resume attempts must not duplicate experiments.
exec 9>/tmp/auv-control-stage-d-mechanisms.lock
flock -n 9 || exit 0
logs=$(mktemp -d "$root/execution/$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX")
report() {
    printf '%s %s\n' "$(date -u +%FT%TZ)" "$*" | tee -a "$logs/experiment.log"
}

matched=8501_Matched_E_F0_P20_O0
actuator=8501_Actuator_E_F0_P20_O0
workers=()
sensitivity_pid=
interrupt() {
    trap - INT TERM
    for pid in "${workers[@]}" ${sensitivity_pid:+"$sensitivity_pid"}; do
        kill "$pid" 2>/dev/null || true
    done
    wait || true
    report 'Execution interrupted. Completed mechanism rows can be reused on restart.'
    exit 130
}
trap interrupt INT TERM

report "Launching six single-compute-thread MATLAB workers. Logs: $logs"
for shard in {1..6}; do
    batch="run_stage_d_mechanisms($shard,6)"
    if (( shard == 1 )); then
        # These jobs both belong to shard 1. Run them first in that worker.
        batch="jobs=stage_d_jobs(); assert(jobs.ID(43)==string('$matched') && jobs.ID(67)==string('$actuator')); run_stage_d_mechanisms(43,234); run_stage_d_mechanisms(67,234); $batch"
    fi
    "$matlab_bin" -singleCompThread -batch "addpath('src'); setup_paths; $batch" \
        >"$logs/shard_$shard.log" 2>&1 &
    workers+=("$!")
done

# The atomic mechanism row is written after the trace has been saved.
while :; do
    if [[ -s "$root/mechanisms/$matched.csv" && -s "$root/mechanisms/$actuator.csv" &&
          -s "$root/traces/$matched.mat" && -s "$root/traces/$actuator.mat" ]]; then
        report 'Starting the healthy seed 8501 sensitivity analysis.'
        "$matlab_bin" -singleCompThread -batch \
            "addpath('src'); setup_paths; stage_d_sensitivity('$root/traces/$matched.mat','$root/traces/$actuator.mat','$root/sensitivity')" \
            >"$logs/sensitivity.log" 2>&1 &
        sensitivity_pid=$!
        break
    fi
    active=0
    for pid in "${workers[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            active=1
            break
        fi
    done
    if (( ! active )); then
        report 'Workers exited before both healthy sensitivity traces were available.'
        break
    fi
    sleep 2
done

status=0
for i in "${!workers[@]}"; do
    if wait "${workers[i]}"; then
        report "Shard $((i + 1)) exited successfully."
    else
        code=$?
        report "Shard $((i + 1)) exited with status $code. See shard_$((i + 1)).log."
        status=1
    fi
done
workers=()

if [[ -z "$sensitivity_pid" ]]; then
    status=1
elif wait "$sensitivity_pid"; then
    report 'Sensitivity MATLAB process exited successfully.'
else
    code=$?
    report "Sensitivity exited with status $code. See sensitivity.log."
    status=1
fi
sensitivity_pid=

if ! python3 - "$root" <<'PY' 2>&1 | tee -a "$logs/experiment.log"; then
import csv
from itertools import product
from pathlib import Path
import sys

root = Path(sys.argv[1])
seeds = range(8501, 8507)
profiles = ('Matched', 'Lag', 'DeadZone', 'Exponent', 'Actuator', 'Compound', 'Combined')
eligible = ('Matched', 'Actuator')
jobs = set(product(seeds, profiles, ('C', 'E'), (0, 1), (20,), (0,)))
jobs.update(product(seeds, eligible, ('E',), (0, 1), (0, 12), (0,)))
jobs.update(product(seeds, (*eligible, 'Combined'), ('E',), (1,), (20,), (1,)))
columns = ('Seed', 'Profile', 'Arm', 'Fault', 'Probe_N', 'OfflineTruthControl')
expected = {
    f'{seed}_{profile}_{arm}_F{fault}_P{probe}_O{truth}':
    tuple(map(str, (seed, profile, arm, fault, probe, truth)))
    for seed, profile, arm, fault, probe, truth in jobs
}

folder = root / 'mechanisms'
actual = {path.stem for path in folder.glob('*.csv')}
failed = False
successful = 0
for key in sorted(expected.keys() - actual):
    print(f'Missing mechanism row {key}', file=sys.stderr)
    failed = True
for key in sorted(actual - expected.keys()):
    print(f'Unexpected mechanism row {key}', file=sys.stderr)
    failed = True
for key in sorted(expected.keys() & actual):
    with (folder / f'{key}.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if (len(rows) != 1 or rows[0].get('ID') != key
            or tuple(rows[0].get(column) for column in columns) != expected[key]):
        print(f'Invalid mechanism record for {key}', file=sys.stderr)
        failed = True
        continue
    row = rows[0]
    if row.get('Completed') != '1' or row.get('Failure') != '':
        print(f'Unsuccessful mechanism run {key}: {row.get("Failure")}', file=sys.stderr)
        failed = True
        continue
    decision = root / 'decisions' / f'{key}.csv'
    if not decision.is_file() or not decision.stat().st_size:
        print(f'Missing decision record for {key}', file=sys.stderr)
        failed = True
        continue
    seed, profile, arm, fault, probe, truth = expected[key]
    if seed == '8501' and profile in eligible and arm == 'E' and probe == '20' and truth == '0':
        trace = root / 'traces' / f'{key}.mat'
        if not trace.is_file() or not trace.stat().st_size:
            print(f'Missing sensitivity trace for {key}', file=sys.stderr)
            failed = True
            continue
    successful += 1

print(f'Verified {successful}/{len(expected)} complete successful mechanism runs.')
sys.exit(int(failed))
PY
    status=1
fi

report "Execution finished with status $status."
exit "$status"
