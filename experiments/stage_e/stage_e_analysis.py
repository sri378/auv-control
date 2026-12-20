"""Validate Stage E records and compare controllers within profiles and seeds."""

import argparse
from collections import Counter
import csv
from functools import lru_cache
from hashlib import sha256
from io import StringIO
from itertools import product
from math import factorial, isfinite, isnan
from pathlib import Path
from statistics import mean


ROOT = Path(__file__).resolve().parents[2] / "results" / "stage_e"
PHASES = {
    "development": (
        range(750201, 750207),
        ("Healthy", "FaultOnly", "HealthyActuator", "FaultActuator",
         "Hydro", "Current", "Transport", "Combined"),
        ("Original", "Integral", "DOB"),
    ),
    "refinement": (
        range(750251,750257),
        ("Healthy","FaultOnly","FaultActuator","Combined"),
        ("Integral","DOB","DOBSlow"),
    ),
    "confirmation": (
        range(750301, 750309),
        ("Healthy", "FaultOnly", "FaultActuator", "Current", "Combined"),
        ("Integral", "DOB"),
    ),
}
COLUMNS = ("Seed", "Profile", "Arm", "ID")
POST = "PositionPostOnsetRMSE_m"
EFFORT = "SquaredProducedThrust_N2s"
SLEW = "CommandVariationRMS_Nps"
RATIOS = {EFFORT, SLEW}
MATCHED_LIMITS = {POST: .030, EFFORT: 1.20, SLEW: 1.20}
FAULTS = {"FaultOnly", "FaultActuator", "Combined"}
EVENTS = ("HealthyAlarm", "PreOnsetLatch", "CorrectIsolation", "WrongIsolation",
          "MissedIsolation", "UnresolvedCandidate")
METRICS = (
    "PositionRMSE_m", POST, "TransientRMSE_m", "LateRMSE_m", "MaximumDeviation_m",
    "AttitudeRMSE_deg", "EstPositionRMSE_m", "PositionErrorRMS", "VelocityErrorRMS",
    "AttitudeErrorRMS", "AccelBiasErrorRMS", "GyroBiasErrorRMS", "NormalizedNEES", "NEES95",
    "PositionNEES", "VelocityNEES", "AttitudeNEES", "PositionNEES95", "VelocityNEES95",
    "AttitudeNEES95", "DVLPackets", "DVLNIS", "DVLNIS95", "DepthPackets", "DepthNIS",
    "DepthNIS95", "USBLPackets", "USBLNIS", "USBLNIS95", "DVLLag1Axis1", "DVLLag1Axis2",
    "DVLLag1Axis3", "DepthLag1Axis1", "USBLLag1Axis1", "USBLLag1Axis2", "USBLLag1Axis3",
    "AbsoluteProducedThrust_Ns", EFFORT, "SquaredCommand_N2s", SLEW, "Saturated_pct",
    "NormalizedWrenchRMSE", "AllocationShortfallRMS", "AllocationErrorRMS",
    "AboveAllocationResidualThreshold_pct", "CompensationScaledRMS", "IntegralScaledRMS",
    "ActuatorDisturbanceScaledRMS", "ActuatorResidualAfterCompensationRMS",
    "CompensationBoundFraction", "DisturbanceEstimationRMS", "Runtime_s", "MeanTime_ms",
    "P95Time_ms", "P99Time_ms", "MaxTime_ms", "DeadlineMisses", "PeakBufferBytes",
    "ReplayCalls", "ReplayMean_ms", "ReplayMax_ms", "RegulatorMean_ms", "RegulatorMax_ms",
    "CorrectDelay_s", "Revisions",
)
CONDITIONAL = {
    "CorrectDelay_s", "ReplayMean_ms", "DisturbanceEstimationRMS",
    "DVLLag1Axis1", "DVLLag1Axis2", "DVLLag1Axis3", "DepthLag1Axis1",
    "USBLLag1Axis1", "USBLLag1Axis2", "USBLLag1Axis3",
    "DVLNIS", "DVLNIS95", "DepthNIS", "DepthNIS95", "USBLNIS", "USBLNIS95",
}


def write(path, fields, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def expected_jobs(seeds, profiles, arms):
    return {
        "_".join((str(seed), profile, arm)): (str(seed), profile, arm)
        for seed, profile, arm in product(seeds, profiles, arms)
    }


def numeric_values(row):
    values = {}
    for metric in (*METRICS, *EVENTS):
        value = float(row[metric])
        if not isfinite(value) and not (isnan(value) and metric in CONDITIONAL):
            raise ValueError(f"nonfinite value for {metric}")
        if metric in EVENTS and value not in (0, 1):
            raise ValueError(f"invalid binary event for {metric}")
        if metric in RATIOS and value <= 0:
            raise ValueError(f"nonpositive paired denominator for {metric}")
        values[metric] = value
    return values


def reconcile(root, phase, expected):
    plan_path = root / f"{phase}_plan.csv"
    with plan_path.open(newline="") as stream:
        plan = [tuple(row[column] for column in COLUMNS) for row in csv.DictReader(stream)]
    if Counter(plan) != Counter((*key, job_id) for job_id, key in expected.items()):
        raise ValueError(f"{plan_path} differs from the declared {phase} design")

    folder = root / phase
    actual = {path.stem: path for path in folder.glob("*.csv")}
    manifest = []
    valid = {}
    for job_id, key in expected.items():
        path = folder / (job_id + ".csv")
        entry = dict(zip(COLUMNS, (*key, job_id))) | {
            "Status": "Missing", "Failure": "", "RawCSV": f"{phase}/{path.name}", "SHA256": "",
        }
        manifest.append(entry)
        if job_id not in actual:
            continue
        try:
            payload = path.read_bytes()
            entry["SHA256"] = sha256(payload).hexdigest()
            row, = csv.DictReader(StringIO(payload.decode("utf-8-sig"), newline=""))
            if tuple(row[column] for column in COLUMNS) != (*key, job_id):
                raise ValueError("CSV identifiers differ from the scheduled identifiers")
            if row["Completed"] == "0" and row["Failure"]:
                entry.update(Status="Failed", Failure=row["Failure"])
                continue
            if row["Completed"] != "1" or row["Failure"]:
                raise ValueError("inconsistent completion flag and failure message")
            valid[key] = numeric_values(row)
            entry["Status"] = "Complete"
        except (OSError, ValueError, TypeError, KeyError, csv.Error) as error:
            entry.update(Status="Invalid", Failure=str(error))
    unexpected = [actual[job_id] for job_id in sorted(actual.keys() - expected.keys())]
    unexpected.extend(sorted(folder.glob("*.partial")))
    for path in unexpected:
        manifest.append(dict(ID=path.stem, Status="Unexpected", RawCSV=f"{phase}/{path.name}"))
    return valid, manifest


def count_vectors(n, remaining):
    """Yield all multiplicities for n outcomes with the prescribed total."""
    if n == 1:
        yield (remaining,)
        return
    for first in range(remaining + 1):
        for rest in count_vectors(n - 1, remaining - first):
            yield (first, *rest)


@lru_cache(maxsize=None)
def bootstrap_weights(n):
    weights = []
    for counts in count_vectors(n, n):
        weight = factorial(n)
        for count in counts:
            weight //= factorial(count)
        weights.append((counts, weight))
    return weights


def paired_interval(values):
    """Percentile interval over the exact distribution of seed resample means."""
    n = len(values)
    if n == 0:
        return "", "", ""
    distribution = sorted(
        (sum(count * value for count, value in zip(counts, values)) / n, weight)
        for counts, weight in bootstrap_weights(n)
    )
    size = n**n
    low_rank = (size + 39) // 40
    high_rank = (39 * size + 39) // 40
    cumulative = 0
    low = None
    for value, weight in distribution:
        cumulative += weight
        if low is None and cumulative >= low_rank:
            low = value
        if cumulative >= high_rank:
            return mean(values), low, value
    raise ArithmeticError("bootstrap probabilities did not sum to one")


def extremes(samples):
    if not samples:
        return dict(Min="", MinSeed="", Max="", MaxSeed="")
    first, last = min(samples), max(samples)
    return dict(Min=first[0], MinSeed=first[1], Max=last[0], MaxSeed=last[1])


def applicable_events(profile):
    if profile in FAULTS:
        return EVENTS[1:]
    return ("HealthyAlarm", "UnresolvedCandidate")


def summarize(seeds, profiles, arms, records):
    summary, worst, events = [], [], []
    for arm in arms:
        for profile in profiles:
            runs = [(seed, records[str(seed), profile, arm]) for seed in seeds
                    if (str(seed), profile, arm) in records]
            group = dict(Profile=profile, Arm=arm, Scheduled=len(seeds), Complete=len(runs))
            for metric in METRICS:
                finite = [(row[metric], seed) for seed, row in runs if isfinite(row[metric])]
                summary.append(group | dict(Metric=metric, N=len(finite),
                                             Mean=mean(v for v, _ in finite) if finite else "")
                               | extremes(finite))
            for event in applicable_events(profile):
                events.append(group | dict(Event=event, Count=sum(int(row[event]) for _, row in runs)))

        for metric in METRICS:
            finite = [(row[metric], int(seed), profile) for (seed, profile, name), row
                      in records.items() if name == arm and isfinite(row[metric])]
            if finite:
                low, high = min(finite), max(finite)
                worst.append(dict(Arm=arm, Metric=metric, N=len(finite),
                                  Min=low[0], MinSeed=low[1], MinProfile=low[2],
                                  Max=high[0], MaxSeed=high[1], MaxProfile=high[2]))
    return summary, worst, events


def compare(seeds, profiles, arms, records):
    contrasts = [("Integral", "DOB")]
    if "DOBSlow" in arms:
        contrasts.extend([("Integral","DOBSlow"),("DOB","DOBSlow")])
    if "Original" in arms:
        contrasts.extend([("Original", "Integral"), ("Original", "DOB")])
    output = []
    for profile, (baseline, candidate) in product(profiles, contrasts):
        pairs = [(seed, records[str(seed), profile, baseline], records[str(seed), profile, candidate])
                 for seed in seeds if (str(seed), profile, baseline) in records
                 and (str(seed), profile, candidate) in records]
        for metric in (*METRICS, *applicable_events(profile)):
            use_ratio = metric in RATIOS
            samples = []
            for seed, before, after in pairs:
                a, b = before[metric], after[metric]
                if isfinite(a) and isfinite(b):
                    samples.append((b / a if use_ratio else b - a, seed))
            average, low, high = paired_interval(tuple(value for value, _ in samples))
            output.append(dict(Profile=profile, Baseline=baseline, Candidate=candidate,
                               Metric=metric, Type="ratio" if use_ratio else "difference",
                               Scheduled=len(seeds), Complete=len(pairs), N=len(samples),
                               Mean=average, CI95Low=low, CI95High=high) | extremes(samples))
    return output


def evaluate(profiles, pairs, arm="DOB"):
    primary = {(row["Profile"], row["Metric"]): row for row in pairs
               if (row["Baseline"], row["Candidate"]) == ("Integral", arm)}
    output = []
    for matched_profile, (metric, limit) in product(("Healthy", "FaultOnly"), MATCHED_LIMITS.items()):
        row = primary[matched_profile, metric]
        complete = row["N"] == row["Scheduled"]
        result = ("Pass" if row["CI95High"] <= limit else "Fail") if complete else "Incomplete"
        output.append(row | dict(Assessment="MatchedNonInferiority", MeanLimit="",
                                 Upper95Limit=limit, Result=result))
    for profile in profiles:
        if profile == "Healthy":
            continue
        row = primary[profile, POST]
        if profile in FAULTS:
            assessment = "FaultTrackingBenefit"
        elif profile == "HealthyActuator":
            assessment = "HealthyActuatorTrackingBenefit"
        else:
            assessment = "GeneralDisturbanceTrackingBenefit"
        result = "Incomplete"
        if row["N"] == row["Scheduled"]:
            result = "Pass" if row["Mean"] <= -.010 and row["CI95High"] < 0 else "Fail"
        output.append(row | dict(Assessment=assessment, MeanLimit=-.010, Upper95Limit=0,
                                 Result=result))
    return output


def analyze(phase, root=ROOT):
    seeds, profiles, arms = PHASES[phase]
    expected = expected_jobs(seeds, profiles, arms)
    records, manifest = reconcile(root, phase, expected)
    summary, worst, events = summarize(seeds, profiles, arms, records)
    pairs = compare(seeds, profiles, arms, records)
    gates = evaluate(profiles, pairs)
    if "DOBSlow" in arms:
        gates.extend(evaluate(profiles, pairs, "DOBSlow"))
    tracking_samples = []
    for seed, profile in product(seeds, profiles):
        before = records.get((str(seed), profile, "Integral"))
        after = records.get((str(seed), profile, "DOB"))
        if before is not None and after is not None:
            tracking_samples.append(dict(
                Seed=seed, Profile=profile,
                IntegralPost_m=before[POST], DOBPost_m=after[POST],
                Difference_m=after[POST]-before[POST],
                TransientDifference_m=after["TransientRMSE_m"]-before["TransientRMSE_m"],
                LateDifference_m=after["LateRMSE_m"]-before["LateRMSE_m"],
                ProducedThrustRatio=after[EFFORT]/before[EFFORT]))
    tables = {
        "tracking_samples": (("Seed","Profile","IntegralPost_m","DOBPost_m","Difference_m",
                              "TransientDifference_m","LateDifference_m","ProducedThrustRatio"),tracking_samples),
        "manifest": ((*COLUMNS, "Status", "Failure", "RawCSV", "SHA256"), manifest),
        "summary": (tuple(summary[0]), summary),
        "worst": (("Arm", "Metric", "N", "Min", "MinSeed", "MinProfile",
                   "Max", "MaxSeed", "MaxProfile"), worst),
        "events": (tuple(events[0]), events),
        "pairs": (tuple(pairs[0]), pairs),
        "gates": (tuple(gates[0]), gates),
    }
    for name, (fields, rows) in tables.items():
        write(root / f"{phase}_{name}.csv", fields, rows)
    counts = Counter(row["Status"] for row in manifest)
    print(f"{phase}: {len(records)}/{len(expected)} valid completed records. {dict(counts)}")
    for row in gates:
        print(f"{row['Profile']} {row['Assessment']} {row['Metric']}: {row['Result']} "
              f"(mean {row['Mean']}, upper 95% {row['CI95High']}, n={row['N']})")
    return counts == {"Complete": len(expected)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=PHASES)
    args = parser.parse_args()
    raise SystemExit(0 if analyze(args.phase) else 1)
