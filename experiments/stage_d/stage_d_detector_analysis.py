"""Independent Stage D per-run and detector-decision audit (standard library only).

No simulations, reserved results, or confirmation results are read. Run after all
scheduled outputs exist; --allow-incomplete is only for progress diagnostics.
"""
from collections import defaultdict
from csv import DictReader, DictWriter
from itertools import product
import json
from math import isclose, isfinite, sqrt
from pathlib import Path
from random import Random
from statistics import mean
import sys

ROOT = Path("results/stage_d")
EVENTS = ("HealthyAlarm", "PreOnsetLatch", "CorrectIsolation", "WrongIsolation", "MissedIsolation")
METRICS = ("PositionPostOnsetRMSE_m", "PositionRMSE_m", "MaximumDeviation_m",
           "SquaredProducedThrust_N2s", "SquaredCommand_N2s", "CommandVariationRMS_Nps",
           "NormalizedWrenchRMSE", "NormalizedNEES", "NEES95", "DVLNIS", "DVLNIS95",
           "DepthNIS", "DepthNIS95", "USBLNIS", "USBLNIS95", "CorrectDelay_s")
CHANGED = set(EVENTS) | {"Detector", "FirstLatch_s", "LatchIndex", "UnresolvedCandidate",
    "CorrectDelay_s", "PreMeanGap", "PreMeanScore", "PreMaxStreak",
    "PostTrueWinnerFraction", "PostMeanTrueRunnerUpGap", "FinalTrueThrusterHealth", "FinalHealthBiasRMS"}
PROFILES = ("Matched", "Lag", "DeadZone", "Exponent", "Actuator", "Compound", "Combined")
BOOTSTRAPS = 20000
BOOTSTRAP_SEED = 18042026


def read(path):
    with path.open(newline="") as stream:
        return list(DictReader(stream))


def write(path, rows):
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", newline="") as stream:
        writer = DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(rows)


def number(row, key):
    return float(row[key])


def equal(a, b):
    try:
        x, y = float(a), float(b)
        return (not isfinite(x) and not isfinite(y)) or isclose(x, y, rel_tol=1e-10, abs_tol=1e-10)
    except ValueError:
        return a == b


def wilson(k, n):
    if not n:
        return float("nan"), float("nan")
    z = 1.959963984540054
    center = (k/n+z*z/(2*n))/(1+z*z/n)
    half = z*sqrt(k/n*(1-k/n)/n+z*z/(4*n*n))/(1+z*z/n)
    return max(0, center-half), min(1, center+half)


def interval(values):
    if not values:
        return float("nan"), float("nan"), float("nan")
    rng = Random(BOOTSTRAP_SEED)
    draws = sorted(mean(rng.choices(values, k=len(values))) for _ in range(BOOTSTRAPS))
    return mean(values), draws[499], draws[19499]


def events_from_trace(trace, fault):
    latch = next((r for r in trace if number(r, "Latched") > 0), None)
    time = number(latch, "Time_s") if latch else -1
    index = int(number(latch, "Latched")) if latch else 0
    pre = latch is not None and time < 15
    correct = bool(fault and latch and not pre and index == 2)
    return {"FirstLatch_s": time, "LatchIndex": index,
            "HealthyAlarm": int(not fault and latch is not None),
            "PreOnsetLatch": int(fault and pre), "CorrectIsolation": int(correct),
            "WrongIsolation": int(fault and latch is not None and not pre and not correct),
            "MissedIsolation": int(fault and latch is None),
            "CorrectDelay_s": time-15 if correct else float("nan"),
            "UnresolvedCandidate": int(latch is None and any(number(r,"Candidate") > 0 for r in trace))}


def audit_trace(path, row):
    trace = read(path)
    assert len(trace) == 377, (path, len(trace))
    candidate = streak = latched = 0
    for tick, r in enumerate(trace):
        assert equal(number(r,"Time_s"), 2.4+.1*tick), (path,tick,"time")
        scores = [number(r,"Score"+str(i)) for i in range(1,9)]
        order = sorted(range(8), key=lambda i: (-scores[i],i))
        winner = order[0]+1
        assert int(number(r,"Winner")) == winner, (path,tick,"winner")
        assert equal(number(r,"Score"), scores[order[0]]), (path,tick,"score")
        assert equal(number(r,"Gap"), scores[order[0]]-scores[order[1]]), (path,tick,"gap")
        singular = number(r,"NominalSigmaMin" if "NominalSigmaMin" in r else "SigmaMin")
        qualified = (singular >= .23 and number(r,"Score") >= .15
                     and number(r,"Gap") >= .07 and number(r,"Loss"+str(winner)) >= .23)
        if not qualified:
            candidate = streak = 0
        elif candidate == winner:
            streak += 1
        else:
            candidate, streak = winner, 1
        if not latched and streak >= 3:
            latched = candidate
        assert (candidate,streak,latched) == tuple(int(number(r,k)) for k in ("Candidate","Streak","Latched")), (path,tick,"persistence")
    expected = events_from_trace(trace, int(row["Fault"]))
    for key, value in expected.items():
        assert equal(row[key],value), (path,key,row[key],value)
    assert sum(int(row[k]) for k in EVENTS[1:]) == int(row["Fault"]), (path,"event partition")
    return len(trace)


def expected_mechanisms():
    primary = set(product(map(str,range(8501,8507)),PROFILES,"CE",("0","1"),("20",),("0",)))
    extra = set(product(map(str,range(8501,8507)),("Matched","Actuator"),("E",),("0","1"),("0","12"),("0",)))
    oracle = set(product(map(str,range(8501,8507)),("Matched","Actuator","Combined"),("E",),("1",),("20",),("1",)))
    return primary|extra|oracle


def load_mechanisms(allow_incomplete):
    expected = expected_mechanisms()
    rows, trace_count = {}, 0
    keys = ("Seed","Profile","Arm","Fault","Probe_N","OfflineTruthControl")
    for path in sorted((ROOT/"mechanisms").glob("*.csv")):
        row, = read(path)
        key = tuple(row[k] for k in keys)
        assert key in expected and key not in rows, (path,key)
        rows[key] = row
        if row["Completed"] == "1":
            trace_count += audit_trace(ROOT/"decisions"/(row["ID"]+".csv"), row)
    if not allow_incomplete:
        assert set(rows) == expected, ("missing mechanism",expected-set(rows))
    return list(rows.values()), trace_count


def load_probe():
    profiles = ("Matched","Healthy","Actuator","HealthyActuator","Transport")
    policies = ("Fixed20","Fixed12","Fixed0","LatchTaper","Effort20","Effort12")
    expected = set(product(map(str,range(8501,8507)),profiles,policies))
    rows = {}
    for path in sorted(Path("results/effort_timing/runs").glob("*.csv")):
        row, = read(path)
        key = tuple(row[k] for k in ("Seed","Profile","Policy"))
        assert key in expected and key not in rows, (path,key)
        assert row["Completed"] == "1", path
        row["Fault"] = str(int(not row["Profile"].startswith("Healthy")))
        # Probe files retain run metrics but no decision time series.
        t, ix = number(row,"FirstLatch_s"), int(number(row,"LatchIndex"))
        trace = [{"Time_s":t,"Latched":ix,"Candidate":ix}] if ix else []
        expected_events = events_from_trace(trace,int(row["Fault"]))
        for k in (*EVENTS,"CorrectDelay_s"):
            assert equal(row[k],expected_events[k]), (path,k)
        for prefix in ("Produced","Command"):
            total = number(row,"Squared"+prefix+"Thrust_N2s" if prefix=="Produced" else "SquaredCommand_N2s")
            assert isclose(number(row,prefix+"Null_N2s")+number(row,prefix+"WrenchBearing_N2s"),total,rel_tol=1e-9)
        rows[key] = row
    assert set(rows) == expected
    return list(rows.values())


def load_detectors(allow_incomplete):
    expected = set(product(map(str,range(740101,740111)),("Matched","Actuator","Combined"),("0","1")))
    rows, seen, trace_count = [], set(), 0
    for path in sorted((ROOT/"detectors").glob("*.csv")):
        raw = read(path)
        key = tuple(raw[0][k] for k in ("Seed","Profile","Fault"))
        assert key in expected and key not in seen, (path,key)
        seen.add(key)
        assert all(tuple(r[k] for k in ("Seed","Profile","Fault")) == key for r in raw)
        if raw[0]["Completed"] == "0":
            assert len(raw) == 1
            for detector in ("Frozen","Nuisance"):
                rows.append(raw[0]|{"Detector":detector,"RawCSV":path.as_posix()})
        else:
            assert len(raw) == 2 and {r["Detector"] for r in raw} == {"Frozen","Nuisance"}, path
            a,b = sorted(raw,key=lambda r:r["Detector"])
            for k in a:
                if k not in CHANGED:
                    assert a[k] == b[k], (path,k,"shared trajectory mismatch")
            for row in raw:
                decision = ROOT/"detector_decisions"/(path.stem+"_"+row["Detector"].lower()+".csv")
                trace_count += audit_trace(decision,row)
                rows.append(row|{"RawCSV":path.as_posix()})
    if not allow_incomplete:
        assert seen == expected, ("missing detector",expected-seen)
    return rows,trace_count,len(seen)


def summarize(rows):
    cells = defaultdict(list)
    for row in rows:
        cells[tuple(row[k] for k in ("Profile","Fault","Detector"))].append(row)
    summaries, events, pairs = [],[],[]
    for (profile,fault,detector), raw in sorted(cells.items()):
        done = [r for r in raw if r["Completed"] == "1"]
        meta = dict(Profile=profile,Fault=fault,Detector=detector,Scheduled=len(raw),Complete=len(done),Failures=len(raw)-len(done))
        for metric in METRICS:
            samples = [(number(r,metric),r["Seed"]) for r in done if isfinite(number(r,metric))]
            if samples:
                maximum,seed = max(samples)
                summaries.append(meta|dict(Metric=metric,N=len(samples),Mean=mean(v for v,s in samples),Min=min(v for v,s in samples),Max=maximum,MaxSeed=seed))
        for event in EVENTS:
            if (event == "HealthyAlarm") != (fault == "0"):
                continue
            count = sum(int(r[event]) for r in done)
            lo,hi = wilson(count,len(done))
            events.append(meta|dict(Event=event,Count=count,Trials=len(done),Probability=count/len(done) if done else float("nan"),Wilson95Low=lo,Wilson95High=hi))
    indexed = {(r["Seed"],r["Profile"],r["Fault"],r["Detector"]):r for r in rows}
    for profile,fault in product(("Matched","Actuator","Combined"),("0","1")):
        for metric in (*EVENTS,*METRICS):
            if metric in EVENTS and ((metric == "HealthyAlarm") != (fault == "0")):
                continue
            values = []
            seeds = []
            for seed in map(str,range(740101,740111)):
                a = indexed.get((seed,profile,fault,"Frozen"))
                b = indexed.get((seed,profile,fault,"Nuisance"))
                if a and b and a["Completed"] == b["Completed"] == "1":
                    delta = number(b,metric)-number(a,metric)
                    if isfinite(delta):
                        values.append(delta)
                        seeds.append(seed)
            if values:
                avg,lo,hi = interval(values)
                pairs.append(dict(Profile=profile,Fault=fault,Contrast="Nuisance - Frozen",Metric=metric,N=len(values),Mean=avg,CI95Low=lo,CI95High=hi,Min=min(values),Max=max(values),Seeds=" ".join(seeds)))
    return summaries,events,pairs


def audit_existing_summaries(rows, prefix, keys, consolidated):
    """Check coordinator exports against independently loaded raw run records."""
    indexed = {tuple(r[k] for k in keys):r for r in rows}
    exported = read(ROOT/consolidated)
    assert len(exported) == len(indexed)
    assert {tuple(r[k] for k in keys) for r in exported} == set(indexed)
    for row in exported:
        original = indexed[tuple(row[k] for k in keys)]
        for k,v in original.items():
            if k != "Fault" or "Fault" in row:
                assert row[k] == v, (prefix,k,"consolidated export differs")
    group_keys = keys[1:]
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[k] for k in group_keys)].append(row)
    seen = set()
    summary = read(ROOT/(prefix+"_summary.csv"))
    for row in summary:
        key = tuple(row[k] for k in group_keys)
        metric = row["Metric"]
        assert (key,metric) not in seen
        seen.add((key,metric))
        raw = groups[key]
        done = [r for r in raw if r["Completed"] == "1"]
        samples = [(number(r,metric),int(r["Seed"])) for r in done if isfinite(number(r,metric))]
        top,seed = max(samples)
        for field,value in dict(Scheduled=len(raw),Complete=len(done),N=len(samples),Mean=mean(v for v,s in samples),Max=top,MaxSeed=seed).items():
            assert equal(row[field],value), (prefix,key,metric,field)
    event_rows = read(ROOT/(prefix+"_events.csv"))
    for row in event_rows:
        key = tuple(row[k] for k in group_keys)
        raw = groups[key]
        done = [r for r in raw if r["Completed"] == "1"]
        count = sum(int(r[row["Event"]]) for r in done)
        assert int(row["Count"]) == count and int(row["Trials"]) == len(done)
        lo,hi = wilson(count,len(done))
        assert isclose(number(row,"Wilson95Low"),lo,abs_tol=1e-7)
        assert isclose(number(row,"Wilson95High"),hi,abs_tol=1e-7)
    return dict(MetricCells=len(summary),EventCells=len(event_rows))


def main():
    allow_incomplete = sys.argv[1:] == ["--allow-incomplete"]
    assert not sys.argv[1:] or allow_incomplete
    probe = load_probe()
    mechanisms, mechanism_ticks = load_mechanisms(allow_incomplete)
    existing = {}
    if not allow_incomplete:
        existing["Probe"] = audit_existing_summaries(probe,"probe",("Seed","Profile","Policy"),"probe_runs.csv")
        existing["Mechanism"] = audit_existing_summaries(mechanisms,"mechanism",("Seed","Profile","Arm","Fault","Probe_N","OfflineTruthControl"),"mechanisms.csv")
    detectors,detector_ticks,files = load_detectors(allow_incomplete)
    summary,events,pairs = summarize(detectors)
    for name,data in (("detector_runs.csv",detectors),("detector_summary.csv",summary),
                      ("detector_events.csv",events),("detector_pairs.csv",pairs)):
        write(ROOT/name,data)
    audit = dict(Complete=not allow_incomplete,ProbeRuns=len(probe),MechanismRuns=len(mechanisms),
        MechanismCompleted=sum(r["Completed"]=="1" for r in mechanisms),MechanismDecisionRows=mechanism_ticks,
        DetectorFiles=files,DetectorRows=len(detectors),DetectorCompleted=sum(r["Completed"]=="1" for r in detectors),
        DetectorDecisionRows=detector_ticks,
        ExistingSummaryAudit=existing,
        BootstrapReplicates=BOOTSTRAPS,BootstrapSeed=BOOTSTRAP_SEED,
        Validation="Paired shared fields exactly equal; score/winner/gap/persistence/events independently reconstructed from every saved decision row.",
        Limitation="Per-tick error, covariance, innovations, command and physical-state trajectories not retained; NEES/NIS and tracking independently aggregated from run exports only.")
    (ROOT/"detector_audit.json").write_text(json.dumps(audit,indent=2)+"\n")
    print(json.dumps({k:v for k,v in audit.items()},indent=2))


if __name__ == "__main__":
    main()
