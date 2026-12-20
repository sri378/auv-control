#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
root="$(pwd -P)"
if [[ -f tools/holdout/holdout_serial_timing.m ]]; then
    tooling="$root/tools/holdout"
else
    tooling="$root/experiments/evaluation"
fi
exec 8>"$root/results/evaluation/execution/parallel.lock"
flock -n 8
python3 -B - <<'PY'
import csv
from pathlib import Path

rows = list(csv.DictReader(Path('manifests/evaluation/expected_jobs.csv').open()))
assert len(rows) == 1200 and all(Path(row['ExpectedCSV']).is_file() for row in rows), 'Parallel records are incomplete'
PY
if pgrep -x MATLAB >/dev/null; then
    echo 'A MATLAB workload is already running' >&2
    exit 1
fi
log_dir="$root/results/evaluation/serial"
mkdir -p "$log_dir"
exec 9>"$log_dir/.serial.lock"
flock -n 9
stamp="$(date -u +'%Y%m%dT%H%M%SZ')"
export AUV_HOLDOUT_TOOLING="$tooling"
(
    printf 'Started UTC %s\n' "$(date -u +%FT%TZ)"
    uname -a
    LC_ALL=C lscpu | awk '/^CPU\(s\):|^Model name:|^Architecture:/'
    rc=0
    matlab -singleCompThread -batch "addpath('src'); setup_paths; addpath(getenv('AUV_HOLDOUT_TOOLING')); holdout_serial_timing;" || rc=$?
    printf 'Finished UTC %s status %d\n' "$(date -u +%FT%TZ)" "$rc"
    exit "$rc"
) 2>&1 | tee "$log_dir/session_$stamp.log"
