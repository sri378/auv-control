"""Reconcile and analyze the frozen v1 holdout. This tool does not run simulations."""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import csv
from hashlib import sha256
from io import StringIO
from itertools import product
import json
from math import isfinite, sqrt
from pathlib import Path
from random import Random
from statistics import fmean, median
from tempfile import NamedTemporaryFile

ROOT = Path(__file__).resolve().parents[2]
POST = "PositionPostOnsetRMSE_m"
EFFORT = "SquaredProducedThrust_N2s"
COMMAND_RATE = "CommandVariationRMS_Nps"
DELAY = "CorrectDelay_s"
DETECTOR_EVENTS = (
    "HealthyAlarm", "PreOnsetLatch", "CorrectIsolation", "WrongIsolation",
    "MissedIsolation", "UnresolvedCandidate",
)
FAULT_OUTCOMES = DETECTOR_EVENTS[1:5]
RUN_EVENTS = (
    "MissionFlagExceeded", "NavigationP99GateExceeded", "NavigationHistoryGateExceeded",
    "NavigationDeadlineOverrun",
)
MARGINALS = ("Position", "Velocity", "Attitude")
NIS = ("DVL", "Depth", "USBL")
EXTRA_METRICS = (
    "TransientRMSE_m", "LateRMSE_m", "AbsoluteProducedThrust_Ns",
    "AboveAllocationResidualThreshold_pct", "AccelBiasErrorRMS", "GyroBiasErrorRMS",
    "AllocationShortfallRMS", "Revisions", "ReplayCalls", "ReplayMean_ms", "ReplayMax_ms",
    "RegulatorMean_ms", "RegulatorMax_ms",
    *(sensor + "Lag1Axis" + str(axis)
      for sensor, dim in zip(NIS, (3, 1, 3)) for axis in range(1, dim + 1)),
)
DERIVED = (
    "NormalizedNEESDistanceFromOne",
    *(f"Normalized{metric}NEES{suffix}" for metric in MARGINALS
      for suffix in ("", "DistanceFromOne")),
    *RUN_EVENTS,
)
ALLOWED_FAILURES = {
    "NumericalInstability", "SimulationError", "ConfigurationError",
    "ExportError", "InfrastructureInterruption",
}
RECONCILIATION_FIELDS = (
    "ID", "JobNumber", "Seed", "SeedCluster", "Profile", "Arm", "PairGroup", "Shard",
    "ExpectedCSV", "ObservedPath", "Status", "SHA256", "FailureKind", "FailureIdentifier",
    "Failure", "FailureTime_s", "AttemptID", "RawMAT", "TapeMAT", "OverrunsCSV",
    "TrajectorySHA256",
)


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def read_csv(path):
    reader = csv.DictReader(StringIO(path.read_text(encoding="utf-8-sig"), newline=""), strict=True)
    names = reader.fieldnames
    if not names or not all(names) or len(set(names)) != len(names):
        raise ValueError(f"{path} has an invalid CSV header")
    records = list(reader)
    if any(None in row or None in row.values() for row in records):
        raise ValueError(f"{path} has malformed or truncated CSV rows")
    return records


def write_csv(path, fields, rows):
    with NamedTemporaryFile("w", encoding="utf-8", newline="", delete=False,
                           dir=path.parent, suffix=".partial") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    Path(stream.name).replace(path)


def unique(records, column, label):
    values = {}
    for row in records:
        key = row[column]
        if not key or key in values:
            raise ValueError(f"{label} contains a missing or duplicate {column} {key!r}")
        values[key] = row
    return values


def design(manifests):
    freeze = json.loads((manifests / "freeze.json").read_text())
    protocol = json.loads((manifests / "protocol.json").read_text())
    scenarios = json.loads((manifests / "scenarios.json").read_text())["Scenarios"]
    jobs = unique(read_csv(manifests / "jobs.csv"), "ID", "jobs.csv")
    expected = unique(read_csv(manifests / "expected_jobs.csv"), "ID", "expected_jobs.csv")
    seeds = sorted(protocol["ReservedSeeds"])
    profiles, arms = protocol["ScenarioOrder"], protocol["ArmOrder"]
    matrix = set(product(seeds, profiles, arms))
    if (len(jobs) != freeze["ExpectedSimulationRecords"]
            or len(jobs) != protocol["ExpectedSimulationRecords"]
            or len(jobs) != len(matrix)
            or matrix != {(int(j["Seed"]), j["Profile"], j["Arm"]) for j in jobs.values()}
            or jobs.keys() != expected.keys()):
        raise ValueError("Frozen expected-ID ledger does not match the design matrix")
    for job in jobs.values():
        key = job["ID"]
        assignment = expected[key]
        if (assignment["ExpectedCSV"] != job["ExpectedCSV"]
                or assignment["ExpectedRecords"] != "1"
                or assignment["Status"] != "PLANNED_NOT_EXECUTED"
                or assignment["ExecutionAuthorized"] != "0"
                or key != f'eval_v1_{job["Seed"]}_{job["Profile"]}_{job["Arm"]}'
                or job["ExpectedCSV"] != f"results/evaluation/runs/{key}.csv"
                or job["SeedCluster"] != job["Seed"]
                or job["PairGroup"] != f'{job["Seed"]}_{job["Profile"]}'
                or job["RequiresExecution"] != "1"
                or job["MeasurementSourceID"] != key):
            raise ValueError(f"Expected frozen assignment differs for {key}")
    fault_profiles = {row["Profile"] for row in scenarios if row["Fault"]}
    if protocol["Intervals"]["Repetitions"] != 50_000 or protocol["Intervals"]["PercentileIndicesZeroBased"] != [1249, 48749]:
        raise ValueError("Frozen bootstrap parameters differ")
    return freeze, protocol, fault_profiles, jobs


def number(raw):
    if raw is None or raw.strip() in ("", "NA", "N/A"):
        return float("nan")
    return float(raw)


def metric_values(row, protocol, faulted):
    raw_required = [
        metric for metric in (*protocol["PrimaryMetrics"], *protocol["SecondaryMetrics"])
        if metric not in DERIVED
    ]
    metrics = {name: number(row[name]) for name in raw_required}
    metrics.update({name: number(row.get(name)) for name in EXTRA_METRICS})
    conditional = {DELAY}
    for sensor in NIS:
        if metrics[sensor + "Packets"] == 0:
            conditional.update((sensor + "NIS", sensor + "NIS95", sensor + "Ellipsoid95"))
    for name in raw_required:
        if name in conditional:
            if metrics[name] in (float("inf"), float("-inf")):
                raise ValueError(f"Infinite value for {name}")
        elif not isfinite(metrics[name]):
            raise ValueError(f"Missing or nonfinite required metric {name}")
    for name in DETECTOR_EVENTS:
        if metrics[name] not in (0, 1):
            raise ValueError(f"Non-binary detector event {name}")
    if sum(metrics[name] for name in FAULT_OUTCOMES) != int(faulted):
        raise ValueError("First-latch outcomes do not partition the completed faulted runs")
    if faulted and metrics["HealthyAlarm"]:
        raise ValueError("Healthy alarm present on faulted run")
    delay = metrics[DELAY]
    if (metrics["CorrectIsolation"] and not (isfinite(delay) and 0 <= delay <= 25)
            or not metrics["CorrectIsolation"] and isfinite(delay)):
        raise ValueError("Correct delay is inconsistent with the first latch")
    gates = protocol["EngineeringGates"]
    metrics.update(
        NormalizedNEESDistanceFromOne=abs(metrics["NormalizedNEES"] - 1),
        MissionFlagExceeded=int(metrics[POST] > gates["MissionTrackingFlag_m"]),
        NavigationP99GateExceeded=int(metrics["P99Time_ms"] >= gates["NavigationP99_ms"]),
        NavigationHistoryGateExceeded=int(metrics["PeakBufferBytes"] > gates["HistoryBudgetBytes"]),
        NavigationDeadlineOverrun=int(metrics["DeadlineMisses"] > 0),
    )
    for name in MARGINALS:
        normalized = metrics[name + "NEES"] / 3
        metrics[f"Normalized{name}NEES"] = normalized
        metrics[f"Normalized{name}NEESDistanceFromOne"] = abs(normalized - 1)
    return metrics


def reconcile(run_dir, repo, freeze, protocol, fault_profiles, jobs):
    metadata = {
        "SourceCommit": freeze["SourceCommit"],
        "SourceTree": freeze["SourceTree"],
        "ConfigurationSHA256": freeze["ConfigurationSHA256"],
    }
    paths = {path.stem: path for path in sorted(run_dir.glob("*.csv"))}
    entries, valid, hashes = {}, {}, {}
    physical_ids, problems, overruns, sidecars = Counter(), [], [], []
    for key, job in jobs.items():
        entry = {field: job[field] for field in RECONCILIATION_FIELDS if field in job}
        entry["Status"] = "Missing"
        entries[key] = entry
        if key not in paths:
            continue
        path = paths[key]
        entry.update(ObservedPath=str(path), Status="Invalid")
        try:
            entry["SHA256"] = sha(path)
            records = read_csv(path)
            physical_ids.update(row.get("ID", "") for row in records)
            if len(records) != 1:
                raise ValueError(f"Expected one atomic CSV row, received {len(records)}")
            row = records[0]
            for field, expected in (job | metadata).items():
                if row[field] != expected:
                    raise ValueError(f"Metadata mismatch for {field} ({row[field]!r} != {expected!r})")
            for field in RECONCILIATION_FIELDS:
                if field in row:
                    entry[field] = row[field]
            if not row["AttemptID"]:
                raise ValueError("Missing attempt identifier")
            if row["Completed"] == "0" and row["FailureKind"] in ALLOWED_FAILURES and row["Failure"]:
                entry["Status"] = "Failed"
                continue
            if row["Completed"] != "1" or any(
                row[field] for field in ("FailureKind", "FailureIdentifier", "Failure")
            ):
                raise ValueError("Inconsistent completion and failure fields")
            metrics = metric_values(row, protocol, job["Profile"] in fault_profiles)
            entry["Status"] = "Complete"
            valid[key] = metrics
            hashes[key] = row["TrajectorySHA256"]
            try:
                raw_path = repo / row["RawMAT"]
                if not row["RawMAT"] or not raw_path.is_file() or not raw_path.stat().st_size:
                    raise ValueError("Required raw MATLAB log is unavailable")
                if (job["Arm"] == "final" and int(job["Seed"]) in (9201, 9202, 9203)
                        and job["Profile"] in ("Healthy", "Transport", "Combined")):
                    tape_path = repo / row["TapeMAT"]
                    if not row["TapeMAT"] or not tape_path.is_file() or not tape_path.stat().st_size:
                        raise ValueError("Required final-arm timing tape is unavailable")
                if len(hashes[key]) != 64 or any(c not in "0123456789abcdef" for c in hashes[key]):
                    hashes[key] = ""
                    raise ValueError("Missing or invalid deterministic trajectory hash")
            except (OSError, ValueError) as error:
                sidecars.append(dict(ID=key, Artifact="RawMAT/TapeMAT/TrajectorySHA256", Finding=str(error)))
            try:
                if not row["OverrunsCSV"]:
                    raise ValueError("Missing navigation overrun sidecar reference")
                sidecar = read_csv(repo / row["OverrunsCSV"])
                if len(sidecar) != metrics["DeadlineMisses"]:
                    raise ValueError("Navigation overrun count differs from run row")
                times = []
                latencies = []
                for overrun in sidecar:
                    time_s = float(overrun["Time_s"])
                    latency = float(overrun["NavigationTime_ms"])
                    if (overrun["ID"] != key or not (isfinite(latency) and 10 < latency)
                            or not 0 <= time_s <= 40):
                        raise ValueError(f"Invalid overrun record {overrun}")
                    times.append(time_s)
                    latencies.append(latency)
                if times != sorted(set(times)):
                    raise ValueError("Duplicate or unordered navigation overrun epochs")
                if latencies and abs(max(latencies) - metrics["MaxTime_ms"]) > 1e-8:
                    raise ValueError("Largest sidecar overrun differs from run maximum")
                overruns.extend(sidecar)
            except (OSError, ValueError, KeyError, csv.Error) as error:
                sidecars.append(dict(ID=key, Artifact="OverrunsCSV", Finding=str(error)))
        except (OSError, ValueError, KeyError, csv.Error) as error:
            entry["Failure"] = str(error)
    for key in sorted(paths.keys() - jobs.keys()):
        path = paths[key]
        problems.append(dict(ID=key, Status="Unexpected", ObservedPath=str(path), SHA256=sha(path)))
        try:
            physical_ids.update(row.get("ID", "") for row in read_csv(path))
        except (OSError, ValueError, csv.Error):
            pass
    for path in sorted(run_dir.glob("*.partial")):
        problems.append(dict(ID=path.stem, Status="Partial", ObservedPath=str(path), SHA256=sha(path)))
    for key, count in sorted(physical_ids.items()):
        if count > 1:
            problems.append(dict(ID=key, Status="Duplicate", Failure=f"{count} recorded ID rows"))
        elif key not in jobs and key not in paths:
            problems.append(dict(ID=key, Status="UnexpectedRowID"))
    for key in sorted(jobs.keys() - physical_ids.keys()):
        if entries[key]["Status"] != "Missing":
            problems.append(dict(ID=key, Status="NoMatchingIDRow"))
    return entries, valid, hashes, problems, overruns, sidecars


def cell_seed(profile, contrast, metric):
    payload = f"evaluation-v1|{profile}|{contrast}|{metric}".encode()
    return int(sha256(payload).hexdigest()[:16], 16)


def bootstrap(profile, contrast, metric, values):
    if not values:
        return "", ""
    count = len(values)
    if all(value == values[0] for value in values):
        constant_mean = sum(values) / count
        return constant_mean, constant_mean
    rng = Random(cell_seed(profile, contrast, metric))
    distribution = sorted(sum(rng.choices(values, k=count)) / count for _ in range(50_000))
    return distribution[1249], distribution[48749]


def summarize(samples):
    if not samples:
        return dict(Mean="", Median="", Min="", Max="", MinSeeds="", MaxSeeds="", MinIDs="", MaxIDs="")
    values = [value for value, _, _ in samples]
    low, high = min(values), max(values)
    return dict(Mean=fmean(values), Median=median(values), Min=low, Max=high,
                MinSeeds=" ".join(str(seed) for value, seed, _ in samples if value == low),
                MaxSeeds=" ".join(str(seed) for value, seed, _ in samples if value == high),
                MinIDs=" ".join(key for value, _, key in samples if value == low),
                MaxIDs=" ".join(key for value, _, key in samples if value == high))


def wilson(events, known):
    if known == 0:
        return "", ""
    p = events / known
    z = 1.959963984540054
    scale = 1 + z*z/known
    center = (p + z*z/(2*known)) / scale
    radius = z * sqrt((p*(1-p) + z*z/(4*known))/known) / scale
    return (0 if events == 0 else center - radius,
            1 if events == known else center + radius)


def applicable_events(faulted):
    if faulted:
        return (*FAULT_OUTCOMES, "UnresolvedCandidate", *RUN_EVENTS)
    return ("HealthyAlarm", "UnresolvedCandidate", *RUN_EVENTS)


def arm_summaries(protocol, raw, entries, fault_profiles):
    metrics = [m for m in (*protocol["PrimaryMetrics"], *protocol["SecondaryMetrics"],
                           *EXTRA_METRICS, *DERIVED)
               if m not in DETECTOR_EVENTS and m not in RUN_EVENTS]
    metrics = list(dict.fromkeys(metrics))
    distributions, worst, events = [], [], []
    seeds = sorted(protocol["ReservedSeeds"])
    for profile, arm in product(protocol["ScenarioOrder"], protocol["ArmOrder"]):
        scheduled = [f"eval_v1_{seed}_{profile}_{arm}" for seed in seeds]
        complete = [(seed, key, raw[key]) for seed, key in zip(seeds, scheduled) if key in raw]
        states = Counter(entries[key]["Status"] for key in scheduled)
        common = dict(Profile=profile, Arm=arm, Planned=len(scheduled), Complete=len(complete),
                      Failed=states["Failed"], Missing=states["Missing"], Invalid=states["Invalid"])
        for metric in metrics:
            samples = [(values[metric], seed, key) for seed, key, values in complete
                       if isfinite(values[metric])]
            distributions.append(common | dict(Metric=metric, Finite=len(samples),
                                 FiniteSeeds=" ".join(str(seed) for _, seed, _ in samples))
                                 | summarize(samples))
        for event in (*applicable_events(profile in fault_profiles), "RunFailure", "NumericalInstability"):
            if event in ("RunFailure", "NumericalInstability"):
                count = sum(
                    entries[key]["Status"] == "Failed"
                    and (event == "RunFailure" or entries[key]["FailureKind"] == event)
                    for key in scheduled
                )
                known = states["Complete"] + states["Failed"]
            else:
                count = sum(int(values[event]) for _, _, values in complete)
                known = len(complete)
            n = len(scheduled)
            lo, hi = wilson(count, known)
            events.append(
                common | dict(Event=event, Events=count, Known=known, Unknown=n-known,
                              KnownCaseRate=count/known if known else "",
                              WilsonLower95=lo, WilsonUpper95=hi, ScheduledLower=count/n,
                              ScheduledUpper=(count+n-known)/n)
            )
    for arm in protocol["ArmOrder"]:
        for metric in metrics:
            samples = [(values[metric], int(entries[key]["Seed"]), key)
                       for key, values in raw.items() if entries[key]["Arm"] == arm
                       and isfinite(values[metric])]
            if samples:
                extremes = summarize(samples)
                del extremes["Mean"], extremes["Median"]
                worst.append(dict(Arm=arm, Metric=metric, Finite=len(samples)) | extremes)
    return metrics, distributions, worst, events


def paired_cell(task):
    header, values = task
    profile, contrast, metric = (header[name] for name in ("Profile", "Contrast", "Metric"))
    finite = [(row["Value"], row["Seed"], f'{row["CandidateID"]}/{row["ReferenceID"]}')
              for row in values if row["Included"]]
    a, b = bootstrap(profile, contrast, metric, [value for value, _, _ in finite])
    return header | dict(
        Planned=len(values), Complete=sum(row["CompletePair"] for row in values),
        Finite=len(finite), Conditional=int(len(finite) < len(values)),
        FiniteSeeds=" ".join(str(seed) for _, seed, _ in finite),
        ExcludedSeeds=" ".join(str(row["Seed"]) for row in values if not row["Included"]),
        BootstrapSeed=cell_seed(profile, contrast, metric), Lower95=a, Upper95=b,
    ) | summarize(finite)


def comparison_tasks(protocol, raw, entries, fault_profiles, metrics):
    seeds = sorted(protocol["ReservedSeeds"])
    for profile, contrast in product(protocol["ScenarioOrder"], protocol["Contrasts"]):
        cid, candidate, reference = (contrast[name] for name in ("ID", "Candidate", "Reference"))
        for metric in (*metrics, *applicable_events(profile in fault_profiles), "RunFailure",
                       "NumericalInstability", EFFORT + "_Ratio", COMMAND_RATE + "_Ratio"):
            ratio = metric.endswith("_Ratio")
            core = metric.removesuffix("_Ratio")
            failure_event = metric in ("RunFailure", "NumericalInstability")
            scope = ("Paired categorical run outcomes" if failure_event else
                     "Both first latches correct and post-onset" if metric == DELAY else
                     "Complete finite paired records")
            zero_delay = cid == "replay-arrival" and profile in protocol["Accounting"]["ZeroDelayProfiles"]
            header = dict(Profile=profile, Contrast=cid, Candidate=candidate, Reference=reference,
                          Metric=metric, Operation="Ratio" if ratio else "Difference",
                          ZeroDelayPair=int(zero_delay), Scope=scope)
            values = []
            for seed in seeds:
                a, b = [f"eval_v1_{seed}_{profile}_{arm}" for arm in (candidate, reference)]
                statuses = [entries[key]["Status"] for key in (a, b)]
                complete = all(status == "Complete" for status in statuses)
                v, w = [raw[key][core] if key in raw and core in raw[key] else float("nan")
                        for key in (a, b)]
                if failure_event:
                    v, w = [float(status == "Failed" and
                                  (metric == "RunFailure" or entries[key]["FailureKind"] == metric))
                            if status in ("Complete", "Failed") else float("nan")
                            for key, status in zip((a, b), statuses)]
                reason = ""
                if not complete and not failure_event:
                    reason = f"Candidate {statuses[0]}; reference {statuses[1]}"
                elif not (isfinite(v) and isfinite(w)):
                    reason = "Both arms do not have matching correct post-onset latches" if metric == DELAY else "Unavailable operand"
                elif ratio and w <= 0:
                    reason = "Reference denominator is nonpositive"
                values.append(header | dict(
                    Seed=seed, CandidateID=a, ReferenceID=b,
                    CandidateStatus=statuses[0], ReferenceStatus=statuses[1],
                    CompletePair=int(complete), Included=int(not reason), Exclusion=reason,
                    CandidateValue=v if isfinite(v) else "", ReferenceValue=w if isfinite(w) else "",
                    Value="" if reason else (v/w if ratio else v-w),
                ))
            yield header, values


def gate_tables(protocol, summaries, entries, raw, hashes, rejected, sidecar_issues):
    gates = protocol["EngineeringGates"]
    table = {(r["Profile"], r["Contrast"], r["Metric"]): r for r in summaries}
    contrasts = []
    limits = ((POST, gates["TrackingUpperCI_m"]), (EFFORT + "_Ratio", gates["ProducedSquaredThrustRatioUpperCI"]),
              (COMMAND_RATE + "_Ratio", gates["CommandRateRatioUpperCI"]))
    for profile, (metric, limit) in product(gates["Profiles"], limits):
        row = table[profile, "final-historical", metric]
        eligible = not rejected and row["Complete"] == row["Finite"] == row["Planned"]
        contrasts.append(row | dict(Limit=limit, Eligible=int(eligible),
                                    Pass=int(eligible and row["Upper95"] <= limit)))
    benefit = gates["BenefitScreen"]
    screens = []
    for profile in benefit["FaultProfiles"]:
        row = table[profile, "final-replay", POST]
        eligible = not rejected and row["Complete"] == row["Finite"] == row["Planned"]
        screens.append(row | dict(
            UpperCILimit=benefit["DifferenceUpperCI_m"],
            MinimumReduction=benefit["MinimumMeanReduction_m"],
            Eligible=int(eligible),
            Pass=int(eligible and row["Mean"] <= -benefit["MinimumMeanReduction_m"]
                     and row["Upper95"] < benefit["DifferenceUpperCI_m"]),
        ))
    missing_sidecars = {issue["ID"] for issue in sidecar_issues if issue["Artifact"] == "OverrunsCSV"}
    navigation = []
    for key, entry in entries.items():
        row = {name: entry[name] for name in ("ID", "Seed", "Profile", "Arm", "Status")}
        values = raw.get(key, {})
        complete = entry["Status"] == "Complete"
        p99_pass = complete and values["NavigationP99GateExceeded"] == 0
        memory_pass = complete and values["NavigationHistoryGateExceeded"] == 0
        complete_evidence = complete and key not in missing_sidecars
        no_overrun = complete_evidence and values["NavigationDeadlineOverrun"] == 0
        timing = {m: values.get(m, "") for m in (
            "MeanTime_ms", "P95Time_ms", "P99Time_ms", "MaxTime_ms", "DeadlineMisses", "PeakBufferBytes",
            "ReplayCalls", "ReplayMean_ms", "ReplayMax_ms",
        )}
        navigation.append(row | timing | dict(
            P99Pass=int(p99_pass), LogicalHistoryPass=int(memory_pass),
            OverrunEvidenceComplete=int(complete_evidence), ZeroOverruns=int(no_overrun),
            NavigationGatePass=int(p99_pass and memory_pass),
            ObservedDeadlineFeasibilityPass=int(p99_pass and memory_pass and no_overrun),
        ))
    controls = []
    for profile, seed in product(protocol["Accounting"]["ZeroDelayProfiles"], sorted(protocol["ReservedSeeds"])):
        arrival, replay = (f"eval_v1_{seed}_{profile}_{arm}" for arm in ("arrival", "replay"))
        a, b = hashes.get(arrival, ""), hashes.get(replay, "")
        state = "Unmeasurable"
        if a and b:
            state = "Equal" if a == b else "Mismatch"
        controls.append(dict(Profile=profile, Seed=seed, ArrivalID=arrival, ReplayID=replay,
                             ArrivalTrajectorySHA256=a, ReplayTrajectorySHA256=b, Status=state))
    return contrasts, screens, navigation, controls


def run(args):
    freeze, protocol, faults, jobs = design(args.manifests)
    entries, raw, hashes, problems, overruns, sidecars = reconcile(
        args.runs, args.repo, freeze, protocol, faults, jobs
    )
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    write_csv(out / "reconciliation.csv", RECONCILIATION_FIELDS, [*entries.values(), *problems])
    write_csv(out / "navigation_overruns.csv", ("ID", "Time_s", "NavigationTime_ms"), overruns)
    write_csv(out / "sidecar_issues.csv", ("ID", "Artifact", "Finding"), sidecars)
    rejected = any(row["Status"] in ("Duplicate", "Unexpected", "UnexpectedRowID", "Partial") for row in problems)
    metrics, distributions, worst, events = arm_summaries(protocol, raw, entries, faults)
    if not events:
        raise ValueError("No scheduled event cells")
    tasks = list(comparison_tasks(protocol, raw, entries, faults, metrics))
    if args.workers == 1:
        paired = list(map(paired_cell, tasks))
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as workers:
            paired = list(workers.map(paired_cell, tasks, chunksize=8))
    gates, benefit, navigation, controls = gate_tables(
        protocol, paired, entries, raw, hashes, rejected, sidecars
    )
    tables = {
        "arm_distributions": distributions, "worst_by_arm": worst, "event_rates": events,
        "paired_contrasts": paired, "paired_seeds": [row for _, rows in tasks for row in rows],
        "matched_gates": gates, "benefit_screens": benefit,
        "navigation_gates": navigation, "negative_controls": controls,
        "instability_cases": [row for row in entries.values()
                              if row.get("FailureKind") == "NumericalInstability"],
    }
    for name, rows in tables.items():
        fields = tuple(rows[0]) if rows else RECONCILIATION_FIELDS
        write_csv(out / f"{name}.csv", fields, rows)
    status = {k: sum(r["Status"] == k for r in entries.values())
              for k in ("Complete", "Failed", "Missing", "Invalid")}
    summary = dict(
        PlannedRuns=len(jobs), RunStatus=status, ExtraLedgerFindings=len(problems),
        RunIDReconciliationPassed=not problems and status["Missing"] == status["Invalid"] == 0,
        SidecarIssues=len(sidecars), NavigationOverruns=len(overruns),
        MatchedGateComponentsPassed=sum(row["Pass"] for row in gates),
        MatchedGateComponentsPlanned=len(gates), AllMatchedGatesPassed=all(g["Pass"] for g in gates),
        NegativeControls=dict(Counter(row["Status"] for row in controls)),
        PlannedProfileLevelContrasts=protocol["Accounting"]["ProfileLevelContrasts"],
        PlannedMatchedPairs=protocol["Accounting"]["PlannedMatchedPairs"],
        SeedClusters=protocol["Accounting"]["SeedClusters"],
    )
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifests", type=Path, default=ROOT / "manifests/evaluation")
    parser.add_argument("--repo", type=Path, default=ROOT)
    parser.add_argument("--runs", type=Path, default=ROOT / "results/evaluation/runs")
    parser.add_argument("--output", type=Path, default=ROOT / "results/evaluation/analysis")
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")
    run(args)


if __name__ == "__main__":
    main()
