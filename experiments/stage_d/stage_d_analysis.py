"""Reconcile Stage D run ledgers and summarize within-seed contrasts."""
from collections import defaultdict
from csv import DictReader, DictWriter
from itertools import product
from math import isfinite, sqrt
from pathlib import Path
from random import Random
from statistics import mean

ROOT = Path("results/stage_d")
SEEDS = range(8501, 8507)
PROFILES = ("Matched", "Lag", "DeadZone", "Exponent", "Actuator", "Compound", "Combined")
EVENTS = ("HealthyAlarm", "PreOnsetLatch", "CorrectIsolation", "WrongIsolation", "MissedIsolation")
EFFORT = (
    "SquaredCommand_N2s", "SquaredProducedThrust_N2s", "CommandNull_N2s",
    "ProducedNull_N2s", "ProducedWrenchBearing_N2s", "NormalizedWrenchRMSE",
    "AchievedForceErrorRMS_N", "AchievedMomentErrorRMS_Nm", "PositionPostOnsetRMSE_m",
    "PositionRMSE_m", "CommandVariationRMS_Nps", "Identifiable_pct", "CorrectDelay_s",
    "MaximumDeviation_m", "NormalizedNEES", "DVLNIS", "DepthNIS", "USBLNIS",
)
MECHANISM = (
    "PrePhysicalWrenchRMS", "PreObserverWrenchRMS", "PreObserverMinusPhysicalRMS",
    "PreCommonActualGain", "PreForwardGain", "PreReverseGain",
    "PreShaftErrorMagnitudeCorr", "PreShaftErrorTransientCorr",
    "PreMeanGap", "PreMeanScore", "PreMaxStreak", "PreMeanSigmaMin",
    "PostMeanTrueRunnerUpGap", "PostTrueWinnerFraction", "FinalTrueThrusterHealth",
    "PostRequestErrorRMS", "PostAllocationRMS", "PostNominalShaftResponseRMS",
    "PostPhysicalModelRMS", "PostResponseMismatchRMS", "PostEffectivenessLossRMS",
    "PostResponseLossCross", "FinalHealthBiasRMS",
)


def read(path):
    with path.open(newline="") as stream:
        return list(DictReader(stream))


def write(path, rows):
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="") as stream:
        writer = DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(rows)


def reconcile(folder, columns, expected):
    indexed = {}
    for path in sorted(folder.glob("*.csv")):
        row, = read(path)
        key = tuple(row[c] for c in columns)
        assert key not in indexed and key in expected, (path, key)
        assert row["Completed"] in ("0", "1"), path
        row["RawCSV"] = path.as_posix()
        indexed[key] = row
    assert set(indexed) == expected, (folder, expected - set(indexed))
    return indexed


def val(row, metric):
    try:
        return float(row[metric])
    except (KeyError, ValueError):
        return float("nan")


def paired_interval(values):
    if not values:
        return float("nan"), float("nan"), float("nan")
    rng = Random(4975757)
    sample = sorted(mean(rng.choices(values, k=len(values))) for _ in range(6000))
    return mean(values), sample[150], sample[5849]


def wilson(events, count):
    if not count:
        return float("nan"), float("nan")
    p = events / count
    z = 1.959964
    center = (p + z*z/(2*count))/(1 + z*z/count)
    radius = z * sqrt(p*(1-p)/count + z*z/(4*count*count))/(1 + z*z/count)
    return max(0, center-radius), min(1, center+radius)


def summarized(rows, keys, metrics):
    cells = defaultdict(list)
    for row in rows:
        cells[tuple(row[k] for k in keys)].append(row)
    data, events = [], []
    for key, all_rows in sorted(cells.items()):
        completed = [r for r in all_rows if r["Completed"] == "1"]
        meta = dict(zip(keys, key)) | {"Scheduled":len(all_rows), "Complete":len(completed)}
        for metric in metrics:
            samples = [(val(r,metric), int(r["Seed"])) for r in completed]
            finite = [x for x in samples if isfinite(x[0])]
            if finite:
                high, seed = max(finite)
                data.append(meta | {"Metric":metric, "N":len(finite),
                    "Mean":mean(x[0] for x in finite), "Max":high, "MaxSeed":seed})
        for event in EVENTS:
            if "Fault" in meta and (event == "HealthyAlarm") == (meta["Fault"] == "1"):
                continue
            if "Fault" not in meta and ((event == "HealthyAlarm") != meta["Profile"].startswith("Healthy")):
                continue
            count = sum(int(val(r,event)) for r in completed)
            lo, hi = wilson(count, len(completed))
            events.append(meta | {"Event":event, "Count":count, "Trials":len(completed),
                "Wilson95Low":lo, "Wilson95High":hi})
    return data, events


def contrasts(comparisons, metrics):
    by_metric = []
    for title, pairs in comparisons:
        for metric in metrics:
            finite = []
            for a,b in pairs:
                if a["Completed"]==b["Completed"]=="1":
                    change = val(b,metric)-val(a,metric)
                    if isfinite(change):
                        finite.append(change)
            if finite:
                average, lo, hi = paired_interval(finite)
                by_metric.append({"Contrast":title,"Metric":metric,"N":len(finite),
                    "Mean":average,"CI95Low":lo,"CI95High":hi,
                    "Min":min(finite),"Max":max(finite)})
    return by_metric


def analyze_probe():
    policies = ("Fixed20","Fixed12","Fixed0","LatchTaper","Effort20","Effort12")
    profiles = ("Matched","Healthy","Actuator","HealthyActuator","Transport")
    expected = set(product(map(str, SEEDS), profiles, policies))
    rows = reconcile(Path("results/effort_timing/runs"), ("Seed","Profile","Policy"), expected)
    write(ROOT/"probe_runs.csv", list(rows.values()))
    data, events = summarized(rows.values(), ("Profile","Policy"), EFFORT)
    write(ROOT/"probe_summary.csv",data)
    write(ROOT/"probe_events.csv",events)
    comparisons = [(p+" "+arm+" − Fixed20",
        [(rows[str(seed),p,"Fixed20"],rows[str(seed),p,arm]) for seed in SEEDS])
        for p,arm in product(profiles,policies[1:3])]
    write(ROOT/"probe_pairs.csv", contrasts(comparisons, EFFORT + EVENTS))
    limits = {"PositionPostOnsetRMSE_m":.03,"SquaredProducedThrust_N2s":1.20,
        "CommandVariationRMS_Nps":1.20}
    gates = []
    for policy, metric in product(policies[:3], limits):
        pairs = []
        for seed in SEEDS:
            archived, = read(Path("results/stage_c/development")/f"{seed:06}_Matched_B.csv")
            a = val(archived,metric)
            b = val(rows[str(seed),"Matched",policy],metric)
            pairs.append(b-a if limits[metric]<1 else b/a)
        average, lo, hi = paired_interval(pairs)
        gates.append(dict(Policy=policy,Metric=metric,Mean=average,CI95Low=lo,CI95High=hi,
            Limit=limits[metric],Pass=hi<=limits[metric]))
    write(ROOT/"probe_matched_gates.csv", gates)


def analyze_mechanisms():
    primary = {(str(s),p,a,str(f),"20","0") for s,p,a,f in product(SEEDS,PROFILES,"CE",(0,1))}
    extra = {(str(s),p,"E",str(f),str(v),"0") for s,p,f,v in product(SEEDS,("Matched","Actuator"),(0,1),(0,12))}
    oracle = {(str(s),p,"E","1","20","1") for s,p in product(SEEDS,("Matched","Actuator","Combined"))}
    keys = ("Seed","Profile","Arm","Fault","Probe_N","OfflineTruthControl")
    rows = reconcile(ROOT/"mechanisms",keys,primary|extra|oracle)
    assert all(r["ID"] == f"{s}_{p}_{a}_F{f}_P{v}_O{o}" for (s,p,a,f,v,o),r in rows.items())
    write(ROOT/"mechanisms.csv",list(rows.values()))
    write(ROOT/"experiment_manifest.csv",[dict(zip(keys,key)) | {
        k:r[k] for k in ("ID","Completed","Failure","RawCSV")} for key,r in rows.items()])
    groups = keys[1:]
    data, events = summarized(rows.values(),groups,EFFORT+MECHANISM)
    write(ROOT/"mechanism_summary.csv",data)
    write(ROOT/"mechanism_events.csv",events)
    comparisons = [(f"{a} F{f} {p} − Matched",
        [(rows[str(s),"Matched",a,str(f),"20","0"],rows[str(s),p,a,str(f),"20","0"]) for s in SEEDS])
        for p,a,f in product(PROFILES[1:],"CE",(0,1))]
    comparisons.extend((f"E {p} faulted offline truth control − measured estimate",
        [(rows[str(s),p,"E","1","20","0"],rows[str(s),p,"E","1","20","1"]) for s in SEEDS])
        for p in ("Matched","Actuator","Combined"))
    comparisons.extend((f"E {p} F{f} {v}N − 20N",
        [(rows[str(s),p,"E",str(f),"20","0"], rows[str(s),p,"E",str(f),str(v),"0"]) for s in SEEDS])
        for p,f,v in product(("Matched","Actuator"),(0,1),(0,12)))
    comparisons.extend(("E "+p+" F"+str(f)+" − C",
        [(rows[str(s),p,"C",str(f),"20","0"],rows[str(s),p,"E",str(f),"20","0"]) for s in SEEDS])
        for p,f in product(PROFILES,(0,1)))
    write(ROOT/"mechanism_pairs.csv",contrasts(comparisons,EFFORT+MECHANISM+EVENTS))


if __name__ == "__main__":
    import sys
    if sys.argv[1:] != ["mechanisms"]:
        analyze_probe()
    if sys.argv[1:] != ["probe"]:
        analyze_mechanisms()
