"""Reconcile exploratory jobs and analyze the matched seed contrasts."""
import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import csv
from hashlib import sha256
from math import isfinite
from pathlib import Path
from random import Random
from statistics import mean, median

ROOT = Path(__file__).resolve().parents[2] / "results/sensitivity"
METRICS = """
PositionErrorRMS PositionRMSE_m PositionPostOnsetRMSE_m NormalizedNEES NEESDistanceFromOne
PositionNEES VelocityNEES AttitudeNEES NEES95 NEESEllipsoid95
PositionNEES95 VelocityNEES95 AttitudeNEES95 PositionEllipsoid95 VelocityEllipsoid95 AttitudeEllipsoid95
DVLNIS DepthNIS USBLNIS DVLNIS95 DepthNIS95 USBLNIS95 DVLEllipsoid95 DepthEllipsoid95 USBLEllipsoid95
MaximumDeviation_m MaxEstimation_m MissionFlag
DVLDelivered DVLAccepted DVLTooOld DepthDelivered DepthAccepted DepthTooOld
USBLDelivered USBLAccepted USBLTooOld USBLEndUndelivered USBLMinAge_ms USBLMaxAge_ms
AdmissionOld DuplicatePackets InvalidPackets MaxReplaySteps ReplayCalls
MeanTime_ms P95Time_ms P99Time_ms MaxTime_ms DeadlineMisses PeakBufferBytes Runtime_s
""".split()


def read(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def write(name, rows, fields=None):
    if fields is None:
        fields = list(rows[0])
    with (ROOT / name).open("w", newline="") as f:
        writer = csv.DictWriter(f, fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def condition(row):
    return (f"sd{float(row['NoiseSD']):.1f}" if row["Experiment"] == "A"
            else f"{int(row['Delay_ms']):04d}_{row['Mode']}")


def metric(row, key):
    if row["Completed"] != "1":
        return float("nan")
    return float(row[key]) if row[key] else float("nan")


def reconcile():
    jobs = read(ROOT / "jobs.csv")
    expected = {job["ID"]: job for job in jobs}
    paths = {p.stem: p for p in (ROOT / "runs").glob("*.csv") if not p.name.endswith(".partial.csv")}
    assert len(jobs) == len(expected) == 340 and paths.keys() == expected.keys()
    indexed = {}
    records, overruns = [], []
    for job in jobs:
        record, = read(paths[job["ID"]])
        assert all(record[key] == job[key] for key in ("ID", "Seed", "Experiment", "Mode", "Shard"))
        assert all(float(record[key]) == float(job[key]) for key in ("NoiseSD", "Delay_ms"))
        assert record["Completed"] in ("0", "1")
        if record["Completed"] == "1":
            sidecar = read(ROOT / "overruns" / (job["ID"]+".csv"))
            assert len(sidecar) == int(record["DeadlineMisses"])
            assert all(float(update["Navigation_ms"]) > 10 for update in sidecar)
            overruns.extend({"ID": job["ID"], **update} for update in sidecar)
        else:
            assert record["FailureID"] and record["FailureMessage"]
        records.append(record)
        indexed[job["Experiment"], condition(job), int(job["Seed"])] = record
    assert len(indexed) == 340
    write("navigation_overruns.csv", overruns, ["ID", "Time_s", "Navigation_ms"])
    write("runs.csv", records, list(dict.fromkeys(key for row in records for key in row)))
    return indexed


def checks(data, seeds):
    rows = []
    groups = {
        "zero_delay_and_nominal": [("A", "sd1.0"), ("B", "0000_arrival"), ("B", "0000_replay")],
        "beyond_window": [("B", f"{d:04d}_{arm}") for d in (800,1000,1500)
                          for arm in ("arrival","replay")],
    }
    for name, group in groups.items():
        for seed in seeds:
            sample = [data[(*key,seed)] for key in group]
            complete = all(run["Completed"] == "1" for run in sample)
            equal = complete and len({run["HistorySHA256"] for run in sample}) == 1
            rows.append(dict(Check=name, Seed=seed, Complete=int(complete), Equal=int(equal)))
    write("equivalence.csv", rows)
    return rows


def describe(values):
    if not values:
        return dict(Mean="", Median="", Min="", Max="")
    return dict(Mean=mean(values), Median=median(values), Min=min(values), Max=max(values))


def estimate(task):
    experiment, contrast, key, values = task
    summary = describe(values)
    if not values:
        return summary | dict(Lower95="", Upper95="")
    n = len(values)
    if min(values) == max(values):
        return summary | dict(Lower95=values[0], Upper95=values[0])
    payload = f"sensitivity-v1|{experiment}|{contrast}|{key}"
    rng = Random(int(sha256(payload.encode()).hexdigest()[:16], 16))
    draws = sorted(sum(rng.choices(values, k=n))/n for _ in range(50000))
    return summary | dict(Lower95=draws[1249], Upper95=draws[48749])


def summarize(indexed, workers):
    seeds = sorted({key[2] for key in indexed})
    groups = defaultdict(list)
    for (experiment,group,_), row in indexed.items():
        groups[experiment, group].append(row)
    absolute, rates = [], []
    for (experiment, group), rows in sorted(groups.items()):
        complete = sum(r["Completed"] == "1" for r in rows)
        rates.append(dict(Experiment=experiment, Condition=group, Planned=len(rows), Complete=complete,
                          Failures=len(rows)-complete, MissionFlags=sum(metric(r,"MissionFlag")==1 for r in rows),
                          OverrunRuns=sum(metric(r,"DeadlineMisses")>0 for r in rows)))
        for key in METRICS:
            finite = [(metric(row,key),row["ID"]) for row in rows if isfinite(metric(row,key))]
            desc = describe([val for val, _ in finite])
            absolute.append(dict(Experiment=experiment, Condition=group, Metric=key,
                                 Planned=len(rows), Complete=complete, Finite=len(finite), **desc,
                                 MinIDs=" ".join(i for val,i in finite if val==desc["Min"]),
                                 MaxIDs=" ".join(i for val,i in finite if val==desc["Max"])))
    write("absolute.csv", absolute)
    write("condition_status.csv", rates)
    comparisons = [("A",a,"sd1.0") for a in ("sd0.5","sd2.0")]
    for delay in (0,300,600,700,800,1000,1500):
        key = f"{delay:04d}"
        comparisons.append(("B",key+"_replay",key+"_arrival"))
        if delay:
            comparisons.extend(("B",key+"_"+arm,"0000_"+arm) for arm in ("arrival","replay"))
    metadata, tasks, paired = [], [], []
    for experiment, candidate, reference in comparisons:
        contrast = candidate+"-"+reference
        for key in METRICS:
            values, excluded = [], []
            complete = 0
            for seed in seeds:
                a = indexed[experiment,candidate,seed]
                b = indexed[experiment,reference,seed]
                complete += a["Completed"] == b["Completed"] == "1"
                x,y = metric(a,key),metric(b,key)
                valid = isfinite(x) and isfinite(y)
                if valid:
                    values.append(x-y)
                else:
                    excluded.append(seed)
                paired.append(dict(Experiment=experiment, Contrast=contrast, Metric=key, Seed=seed,
                                   CandidateID=a["ID"], ReferenceID=b["ID"],
                                   Difference=x-y if valid else ""))
            metadata.append(dict(Experiment=experiment, Contrast=contrast, Metric=key, Planned=len(seeds),
                                 CompletePairs=complete, FinitePairs=len(values),
                                 ExcludedSeeds=" ".join(map(str,excluded))))
            tasks.append((experiment,contrast,key,values))
    with ProcessPoolExecutor(max_workers=workers) as executor:
        results = [meta | result for meta,result in zip(metadata,executor.map(estimate,tasks,chunksize=10))]
    write("paired_differences.csv", paired)
    write("paired_summary.csv", results)
    return checks(indexed,seeds)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    data = reconcile()
    check = summarize(data,args.workers)
    complete = sum(row["Completed"] == "1" for row in data.values())
    print(f"{complete}/340 complete; {sum(r['Equal'] for r in check)}/{len(check)} exact history checks.")
