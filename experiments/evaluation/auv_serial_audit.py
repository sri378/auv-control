"""Independently verify the nine serial tape supplements and their closed-loop origins."""
import math
from itertools import product
from pathlib import Path

import numpy as np
from scipy.io import loadmat

from auv_holdout_audit import number, rows

ROOT = Path("results/evaluation")
SENSORS = ("dvl", "depth", "usbl")


def load(path, key):
    return loadmat(path, struct_as_record=False, squeeze_me=True, variable_names=[key])[key]


def events(cell):
    return np.atleast_1d(cell).ravel()


def close(actual, expected):
    np.testing.assert_allclose(actual, expected, atol=2e-12, rtol=2e-12)


def validate_tape(tape):
    assert tape.maxAge == .70 and len(tape.packets) == len(tape.events) == 4001
    seen = set()
    for epoch, (packet, cell) in enumerate(zip(tape.packets, tape.events)):
        assert packet.tick == 2 * epoch and packet.time == packet.tick * .005
        assert np.shape(packet.imu) == (6,) and np.all(np.isfinite(packet.imu))
        for event in events(cell):
            code = SENSORS.index(event.sensor) + 1
            assert event.id == 3 * event.acquisitionTick + code
            assert event.arrivalTick == packet.tick and event.acquisitionTick <= packet.tick
            assert event.arrivalTime == packet.time and event.acquisitionTime == event.acquisitionTick * .005
            assert event.id not in seen
            seen.add(event.id)
    return seen


def validate_reference(reference, seen, mode, log):
    assert reference.posterior.shape == (241, 4001)
    assert reference.adapted.shape == (18, 4001)
    assert reference.counters.shape == (4001, 6)
    assert np.all(reference.counters[:, 1:4] == 0)
    assert np.sum(reference.counters[:, 0]) == len(seen)
    admitted = set()
    for epoch, cell in enumerate(reference.events):
        for event in events(cell):
            assert event.id in seen and event.id not in admitted
            admitted.add(event.id)
            assert event.arrivalTick == 2 * epoch
            assert event.processingTick == (event.arrivalTick if mode == "arrival" else event.acquisitionTick)
            r = np.atleast_1d(event.innovation.residual)
            s = np.atleast_2d(event.innovation.S)
            close(r @ np.linalg.solve(s, r), event.innovation.nis)
            if mode == "replay":
                sensor = SENSORS.index(event.sensor) + 1
                close(event.innovation.nis, log.nis[sensor, event.arrivalTick])
    assert seen == admitted
    if mode == "replay":
        np.testing.assert_array_equal(reference.adapted, log.estimate[:, ::2])
        error = log.physicalError[:, ::2].T
        # MATLAB stores P(:) by columns. Covariances are symmetric.
        covariance = reference.posterior[16:].T.reshape(-1, 15, 15).transpose(0, 2, 1)
        full = np.einsum("nk,nk->n", error, np.linalg.solve(covariance, error[..., None])[..., 0])
        close(full, log.nees[::2])
        for j in range(3):
            sl = slice(3*j, 3*j+3)
            part, block = error[:, sl], covariance[:, sl, sl]
            score = np.einsum("nk,nk->n", part, np.linalg.solve(block, part[..., None])[..., 0])
            close(score, log.commonNEES[j, ::2])


def validate_times(stem, reference):
    summary, = rows(Path(str(stem) + "_summary.csv"))
    samples = rows(Path(str(stem) + "_epochs.csv"))
    assert len(samples) == int(summary["Epochs"]) == 4001
    assert summary["ExactReferenceMatch"].lower() in ("true", "1")
    ticks = np.array([int(s["Tick"]) for s in samples])
    np.testing.assert_array_equal(ticks, np.arange(4001)*2)
    times = np.array([float(s["Navigation_ms"]) for s in samples])
    logical = np.array([float(s["LogicalBytes"]) for s in samples])
    steps = np.array([int(s["ReplayedSteps"]) for s in samples])
    assert np.all(np.isfinite(times)) and np.all(times >= 0)
    np.testing.assert_array_equal(steps,reference.counters[:,4])
    ranked = np.sort(times)
    for key, value in {
        "FirstEpoch_ms": times[0], "Mean_ms": times.mean(), "P95_ms": ranked[math.ceil(.95*len(times))-1],
        "P99_ms": ranked[math.ceil(.99*len(times))-1], "Max_ms": times.max(),
        "PeakLogicalBytes": logical.max(), "DeadlineMisses": np.sum(times > 10), "ReplayCalls": np.sum(steps > 0),
    }.items():
        close(value, number(summary, key))
    startup_times = times.copy()
    startup_times[0] += number(summary, "FilterInit_ms")
    check_cold = {
        "InitPlusFirstEpoch_ms": startup_times[0],
        "MaxIncludingInit_ms": startup_times.max(),
        "DeadlineMissesIncludingInit": np.sum(startup_times > 10),
    }
    for key, value in check_cold.items():
        close(number(summary, key), value)
    return int(np.sum(times > 10)), times.max()


def audit():
    misses = 0
    maximum = 0.
    admitted = 0
    for seed, profile in product((9201, 9202, 9203), ("Healthy", "Transport", "Combined")):
        job = f"eval_v1_{seed}_{profile}_final"
        tape = load(ROOT / "tapes" / (job+".mat"), "tape")
        log = load(ROOT / "raw" / (job+".mat"), "log")
        seen = validate_tape(tape)
        admitted += len(seen)
        for mode in ("arrival", "replay"):
            reference = load(ROOT / "serial" / f"{job}_{mode}_reference.mat", "reference")
            validate_reference(reference, seen, mode, log)
            for rep in (1, 2):
                stem = ROOT / "serial" / f"{job}_{mode}_{rep}"
                miss, late = validate_times(stem, reference)
                misses += miss
                maximum = max(late,maximum)
    print(f"Verified 9 tapes, {admitted} unique delivered events across tapes, 18 reference histories and 36 timed repetitions. "
          f"Observed {misses} epoch overruns, worst update {maximum:.8g} ms.")


if __name__ == "__main__":
    audit()
