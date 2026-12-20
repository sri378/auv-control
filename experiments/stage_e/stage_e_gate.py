"""Evaluate the frozen feasibility gate with an exact paired bootstrap."""
import csv
from itertools import product
from math import ceil
from pathlib import Path
from statistics import mean

ROOT = Path("results/stage_e")


def records(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def exact(values):
    n = len(values)
    draws = sorted(sum(draw) / n for draw in product(values, repeat=n))
    return tuple([mean(values)] + [draws[ceil(q * len(draws)) - 1] for q in (.025, .975)])


def gate():
    plan = records(ROOT / "gate_plan.csv")
    jobs = {}
    for spec in plan:
        row, = records(ROOT / "gate" / (spec["ID"] + ".csv"))
        assert all(row[k] == v for k, v in spec.items())
        assert row["Completed"] == "1", row
        jobs[row["Seed"], row["Profile"], row["Arm"]] = row
    assert len(jobs) == 120
    assert len(list((ROOT / "gate").glob("*.csv"))) == len(jobs)
    metrics = {
        "PositionPostOnsetRMSE_m": "difference", "TransientRMSE_m": "difference",
        "LateRMSE_m": "difference", "SquaredProducedThrust_N2s": "ratio",
        "CommandVariationRMS_Nps": "ratio", "ActuatorResidualAfterCompensationRMS": "difference",
    }
    contrasts = [("IntegralTrue", "OracleTrue"), ("Integral", "Oracle"),
                 ("OriginalTrue", "IntegralTrue"), ("Integral", "IntegralTrue")]
    output = []
    for profile, (a, b), (metric, mode) in product(
            ("Healthy", "FaultOnly", "HealthyActuator", "FaultActuator"),
            contrasts, metrics.items()):
        pairs = [(float(jobs[str(s), profile, a][metric]),
                  float(jobs[str(s), profile, b][metric]))
                 for s in range(750101, 750107)]
        deltas = [y-x if mode == "difference" else y/x for x, y in pairs]
        value, low, high = exact(deltas)
        output.append(dict(Profile=profile, Baseline=a, Candidate=b, Metric=metric,
                           Type=mode, Mean=value, CI95Low=low, CI95High=high))
    with (ROOT / "gate_pairs.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, output[0])
        writer.writeheader()
        writer.writerows(output)
    lookup = {(r["Profile"], r["Baseline"], r["Candidate"], r["Metric"]): r
              for r in output}
    passed = False
    for profile in ("FaultOnly", "FaultActuator"):
        key = (profile, "IntegralTrue", "OracleTrue")
        tracking = lookup[key + ("PositionPostOnsetRMSE_m",)]
        effort = lookup[key + ("SquaredProducedThrust_N2s",)]
        ok = tracking["Mean"] <= -.010 and tracking["CI95High"] < 0 and effort["Mean"] <= 1.20
        print(profile, "tracking", tracking, "effort", effort, "passes", ok)
        passed |= ok
    print("Numeric oracle feasibility gate:", "passes" if passed else "does not pass")


if __name__ == "__main__":
    gate()
