"""Independent audit; reads the frozen assignment and the actual rows only."""
import csv
import hashlib
import itertools
import json
import math
import random
import statistics
from collections import Counter
from pathlib import Path
from subprocess import check_output

base = Path.cwd()
manifest = base / "manifests/evaluation"
out = base / "results/evaluation"

def rows(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))

def git(*args):
    return check_output(["git", *args]).decode().strip()

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def preflight():
    protocol = json.loads((manifest/"protocol.json").read_text())
    freeze = json.loads((manifest/"freeze.json").read_text())
    expected = rows(manifest/"expected_jobs.csv")
    jobs = rows(manifest/"jobs.csv")
    seeds = list(range(9201,9231))
    scenarios, arms = protocol["ScenarioOrder"], protocol["ArmOrder"]
    grid = {(s,p,a) for s,p,a in itertools.product(seeds,scenarios,arms)}
    assert len(jobs)==len(expected)==len(grid)==1200
    assert Counter(j["Shard"] for j in jobs)=={str(k):300 for k in range(1,5)}
    assert {(int(j["Seed"]),j["Profile"],j["Arm"]) for j in jobs} == grid
    verification = {j["ID"]:j for j in expected}
    for j in jobs:
        n,s,p,a = int(j["JobNumber"]),j["Seed"],j["Profile"],j["Arm"]
        id = f"eval_v1_{s}_{p}_{a}"
        assert j["ID"] == j["MeasurementSourceID"] == id
        assert j["SeedCluster"]==s and j["PairGroup"] == s+"_"+p and j["Shard"] == str(1+(n-1)%4)
        assert j["ExpectedCSV"] == verification[id]["ExpectedCSV"] == "results/evaluation/runs/"+id+".csv"
    assert sum(int(j["ZeroDelayArrivalNegativeControl"]) for j in jobs) == 180
    print("PASS complete crossed assignments")

def number(r,k):
    return float(r[k]) if r.get(k,"").strip() else float("nan")

def bern(r,k):
    return r[k].strip().lower() in ("1","true","yes")

def sample_ci(v,p,c,m):
    key = f"evaluation-v1|{p}|{c}|{m}"
    seed = int(hashlib.sha256(key.encode()).hexdigest()[:16],16)
    rand = random.Random(seed)
    if max(v)==min(v): return v[0],v[0]
    # Same equal-weight MT19937 transformation as random.choices. Sample individual seed vectors.
    size = len(v)
    samples = sorted(sum(v[int(rand.random()*size)] for _ in range(size))/size for _ in range(50000))
    return samples[1249],samples[48749]

def ratios(metric):
    for source in ("SquaredProducedThrust_N2s","CommandVariationRMS_Nps"):
        if metric==source+"_Ratio": return source
    return None

def summarize():
    raw = {}
    jobs = rows(manifest/"jobs.csv")
    for j in jobs:
        row, = rows(base/j["ExpectedCSV"])
        assert all(row[k]==j[k] for k in ("ID","Arm","Seed","Profile"))
        raw[(int(j["Seed"]),j["Profile"],j["Arm"])]=row
    assert set(out.joinpath("runs").glob("*.csv")) == {base/j["ExpectedCSV"] for j in jobs}
    cases = [("final-historical",p,k) for p in ("Healthy","FaultOnly") for k in ("PositionPostOnsetRMSE_m","SquaredProducedThrust_N2s_Ratio","CommandVariationRMS_Nps_Ratio")]
    cases.extend([("final-replay",p,"PositionPostOnsetRMSE_m") for p in ("FaultOnly","FaultActuator","Combined")])
    res = []
    for c,p,m in cases:
        a,b=c.split("-")
        v=[]
        for s in range(9201,9231):
            ra,rb=raw[s,p,a],raw[s,p,b]
            if not (bern(ra,"Completed") and bern(rb,"Completed")): continue
            k = ratios(m) or m
            x,y=number(ra,k),number(rb,k)
            if math.isfinite(x) and math.isfinite(y) and (ratios(m) is None or y>0):
                v.append(x/y if ratios(m) else x-y)
        mean = statistics.mean(v) if v else math.nan
        lo,hi = sample_ci(v,p,c,m) if v else (math.nan,math.nan)
        limit = 0.03 if not ratios(m) else 1.20
        passes = (len(v)==30) and ((mean <= -.010 and hi<0) if c=="final-replay" else hi<=limit)
        res.append((p,c,m,len(v),mean,lo,hi,passes))
    print(json.dumps(res,indent=2))

if __name__=="__main__":
    import sys
    preflight()
    if "--results" in sys.argv: summarize()
