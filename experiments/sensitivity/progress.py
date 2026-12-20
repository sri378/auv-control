"""Report staged and outstanding sensitivity IDs without launching MATLAB."""
from collections import Counter
import csv
from pathlib import Path

root = Path(__file__).resolve().parents[2] / "results/sensitivity"
counts = Counter()
with (root/"jobs.csv").open(newline="") as f:
    for job in csv.DictReader(f):
        path = root/"runs"/(job["ID"]+".csv")
        status = "pending"
        if path.is_file():
            with path.open(newline="") as run:
                rows = list(csv.DictReader(run))
            if len(rows) != 1 or rows[0].get("ID") != job["ID"]:
                status = "invalid"
            else:
                status = {"0":"failed","1":"complete"}.get(rows[0].get("Completed"),"invalid")
        counts[job["Shard"],status] += 1
for shard in ("1","2","3","4"):
    print(shard,", ".join(f"{status}={counts[shard,status]}" for status in ("complete","failed","pending","invalid")))
