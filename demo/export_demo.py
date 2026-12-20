"""Export matched recorded missions and verify their display data."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.io import loadmat

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results/evaluation"
SCENARIOS = {
    "Healthy": ("historical", "final"),
    "Transport": ("historical", "final", "arrival", "replay"),
    "Combined": ("historical", "final"),
}
MANIFESTS = ROOT / "manifests/evaluation"


def changes(time, state):
    indices = np.flatnonzero(np.r_[state[0] != 0, np.diff(state) != 0])
    return [[float(time[i]), int(state[i])] for i in indices]


def geometry(cfg):
    thrust = cfg["thruster"]
    positions, directions = (np.asarray(thrust[key], dtype=float).T
                             for key in ("position", "direction"))
    np.testing.assert_allclose(np.linalg.norm(directions, axis=1), 1, atol=1e-14)
    reconstructed = np.column_stack((directions, np.cross(positions, directions))).T
    np.testing.assert_allclose(reconstructed, cfg["B"], rtol=0, atol=1e-14)
    ned = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    np.testing.assert_allclose(np.cross(positions @ ned.T, directions @ ned.T),
                               reconstructed[3:].T @ ned.T, rtol=0, atol=1e-14)
    return {**{key: np.asarray(thrust[key]).T.tolist() for key in ("position", "direction", "low", "high")},
            "allocation": cfg["B"].tolist()}


def aiding(log, cfg, scenario, row, delays):
    time = log["time"]
    tape = log.get("navTape")
    if isinstance(tape, dict):
        aids = [[int(e.id), e.sensor, float(e.acquisitionTime), float(e.arrivalTime)]
                for delivery in tape["events"] for e in np.asarray(delivery).reshape(-1)]
        source = "recorded navigation tape"
    else:
        aids = []
        for i, (name, delay) in enumerate(zip(("dvl", "depth", "usbl"), delays), 1):
            arrivals = np.flatnonzero(log["sensor"][i])
            ticks = round(delay / cfg["dt"]) if scenario != "Healthy" else 0
            acquisition = arrivals - ticks
            assert np.all(acquisition >= 0) and np.all(acquisition % cfg["period"][name] == 0)
            ages = log["deliveryAge_s"][i-1, arrivals]
            if row["Arm"] == "historical" and scenario == "Healthy":
                assert np.all(ages == -1)
            else:
                np.testing.assert_allclose(ages, ticks*cfg["dt"], rtol=0, atol=1e-14)
            aids.extend([int(3*a+i), name, float(time[a]), float(time[b])]
                        for a, b in zip(acquisition, arrivals))
        source = "accepted sensor ticks and frozen transport delay"
    assert len({event[0] for event in aids}) == len(aids)
    for label in ("DVL", "Depth", "USBL"):
        assert sum(a[1] == label.lower() for a in aids) == int(row[label+"Packets"])
    return sorted(aids, key=lambda event: (event[3], event[0])), source


def export(job, expected, delays):
    mission = job["ID"]
    raw = RESULTS / "raw" / f"{mission}.mat"
    relative = str(raw.relative_to(ROOT))
    source_hash = hashlib.sha256(raw.read_bytes()).hexdigest()
    if relative in expected:
        assert source_hash == expected[relative]
    with (ROOT / job["ExpectedCSV"]).open(newline="") as stream:
        row, = csv.DictReader(stream)
    assert row["Completed"] == "1" and all(row[k] == job[k] for k in ("ID", "Profile", "Arm", "Seed"))
    data = loadmat(raw, variable_names=["log", "config"], simplify_cells=True)
    log, cfg = data["log"], data["config"]
    assert str(log["seed"]) == job["Seed"]
    time = log["time"]
    position, reference, estimate = log["truth"][:3], log["reference"][:3], log["estimate"][:3]
    tracking = np.linalg.norm(log["trackingError"][:3], axis=0)
    estimation = np.linalg.norm(log["estimationError"][:3], axis=0)
    np.testing.assert_allclose(tracking, np.linalg.norm(position-reference, axis=0), atol=1e-12)
    np.testing.assert_allclose(estimation, np.linalg.norm(estimate-position, axis=0), atol=1e-12)
    evaluation_start = round(log["case"]["faultTime"] / cfg["dt"]) * cfg["dt"]
    windows = {"PositionRMSE_m": time >= 0, "PositionPostOnsetRMSE_m": time >= evaluation_start}
    metrics = {key: float(row[key]) for key in windows}
    for key, mask in windows.items():
        np.testing.assert_allclose(np.sqrt(np.mean(tracking[mask]**2)), metrics[key], rtol=0, atol=1e-14)

    case = log["case"]
    health = log["trueHealth"]
    transitions = np.flatnonzero(np.any(np.diff(health, axis=1) != 0, axis=0)) + 1
    fault = None
    if case["fault"]:
        i = case["faultIndex"]-1
        assert len(transitions) == 1 and time[transitions[0]] == case["faultTime"]
        np.testing.assert_allclose(health[i, transitions[0]], 1-case["loss"], rtol=0, atol=1e-14)
        fault = dict(time=case["faultTime"], thruster=i+1, loss=case["loss"])
    else:
        assert not len(transitions) and np.all(health == 1)
    latch = changes(time, log["faultIndex"].astype(int))
    outcome = next((name for key, name in (
        ("HealthyAlarm", "false alarm"), ("PreOnsetLatch", "premature latch"),
        ("CorrectIsolation", "correct isolation"), ("WrongIsolation", "wrong isolation"),
        ("MissedIsolation", "missed isolation")) if row[key] == "1"), "no latch")
    if latch:
        assert latch[0][0] == log["detection"]
        t, thruster = latch[0]
        classification = ("false alarm" if fault is None else "premature latch" if t < fault["time"]
                          else "correct isolation" if thruster == fault["thruster"] else "wrong isolation")
        assert classification == outcome
    else:
        assert outcome == ("missed isolation" if fault else "no latch")

    edges = np.r_[transitions, np.maximum(transitions-1, 0)]
    indices = np.unique(np.r_[np.arange(0, len(time), 10), edges, len(time)-1])

    def samples(values):
        return np.round(np.asarray(values)[..., indices].T, 6).tolist()

    aids, aid_source = aiding(log, cfg, job["Profile"], row, delays)
    return {
        "id": mission, "architecture": job["Arm"], "scenario": job["Profile"], "seed": int(job["Seed"]),
        "source": relative, "source_sha256": source_hash, "source_samples": len(time),
        "metrics": metrics, "evaluation_start": evaluation_start, "time": time[indices].tolist(),
        "reference": samples(reference), "actual": samples(position), "estimated": samples(estimate),
        "orientation": samples(log["truth"][3:6]), "velocity": samples(log["truth"][6:9]),
        "command": samples(log["command"]), "produced": samples(log["produced"]), "health": samples(health),
        "tracking_error": samples(tracking), "estimation_error": samples(estimation),
        "thrusters": geometry(cfg), "sensor_events": aids, "sensor_event_source": aid_source,
        "shadow": {"candidate": changes(time, log["shadowCandidate"].astype(int)), "latch": latch,
                   "outcome": outcome, "affects_allocation": bool(case["adaptive"])},
        "fault": fault,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=SCENARIOS)
    parser.add_argument("--architecture", choices=("historical", "final", "arrival", "replay"))
    args = parser.parse_args()
    with (MANIFESTS / "jobs.csv").open(newline="") as stream:
        jobs = list(csv.DictReader(stream))
    seed = jobs[0]["Seed"]
    inventory = RESULTS / "raw_evidence.sha256"
    expected = dict(reversed(line.split()) for line in inventory.read_text().splitlines()) if inventory.is_file() else {}
    config = json.loads((MANIFESTS / "scenarios.json").read_text())
    delays = config["Mismatch"]["TransportStrong"]["Delay_s"]
    selected = [j for j in jobs if j["Seed"] == seed and j["Arm"] in SCENARIOS.get(j["Profile"], ())
                and args.scenario in (None, j["Profile"]) and args.architecture in (None, j["Arm"])]
    if not selected:
        parser.error("no exported missions match this scenario and architecture")
    for job in selected:
        mission = export(job, expected, delays)
        out = ROOT / "demo/data" / f"{mission['scenario'].lower()}_{mission['architecture']}.json"
        out.write_text(json.dumps(mission, separators=(",", ":"), allow_nan=False)+"\n")
        print(f"{mission['id']}: {len(mission['time'])} samples, {out.stat().st_size} bytes")


if __name__ == "__main__":
    main()
