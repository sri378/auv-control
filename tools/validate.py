"""Check the recorded experiment assignments and paired result coverage."""
import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def rows(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def check_coverage(jobs, folder):
    expected = rows(jobs)
    identifiers = {r["ID"] for r in expected}
    assert len(identifiers) == len(expected)
    assert {p.stem for p in folder.glob("*.csv")} == identifiers
    for name in identifiers:
        record, = rows(folder / f"{name}.csv")
        assert record["ID"] == name
    return len(identifiers)


def main():
    manifest = ROOT / "manifests/evaluation/jobs.csv"
    results = ROOT / "results/evaluation"
    holdout = check_coverage(manifest, results / "runs")
    sensitivity = check_coverage(ROOT / "results/sensitivity/jobs.csv", ROOT / "results/sensitivity/runs")
    jobs = rows(manifest)
    assert holdout == 1200 and sensitivity == 340
    assert len({r["Seed"] for r in jobs}) == 30
    assert len({r["Arm"] for r in jobs}) == 5
    assert len({r["Profile"] for r in jobs}) == 8
    assert len({r["PairGroup"] for r in jobs}) == 240
    paired = rows(results / "analysis/paired_seeds.csv")
    contrasts = rows(results / "analysis/paired_contrasts.csv")
    assert len({(r["Profile"], r["Contrast"], r["Seed"]) for r in paired}) == 960
    assert len({(r["Profile"], r["Contrast"]) for r in contrasts}) == 32
    print("Verified 1,200 holdout and 340 sensitivity records; 240 matched blocks, 960 pairs and 32 contrasts.")


if __name__ == "__main__":
    main()
