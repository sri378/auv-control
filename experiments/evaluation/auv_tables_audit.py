"""Check the aggregate tables directly against the individual job files."""
from collections import defaultdict
import csv
from itertools import product
import math
from statistics import NormalDist, mean, median

from auv_holdout_audit import bern, manifest, number, out, rows, sample_ci

ANALYSIS = out / "analysis"
PRIMARY = {"PositionPostOnsetRMSE_m", "PositionErrorRMS", "NormalizedNEESDistanceFromOne"}


def check(actual, expected):
    value = float(actual) if actual != "" else math.nan
    assert (math.isnan(value) and math.isnan(expected)) or math.isclose(
        value, expected, rel_tol=2e-13, abs_tol=1e-13), (actual, expected)


def derive(row):
    result = {}
    for key, text in row.items():
        try:
            result[key] = float(text)
        except (TypeError, ValueError):
            continue
    for prefix in ("Position","Velocity","Attitude"):
        metric = "Normalized"+prefix+"NEES"
        result[metric] = result[prefix+"NEES"]/3
        result[metric+"DistanceFromOne"] = abs(result[metric]-1)
    result["NormalizedNEESDistanceFromOne"] = abs(result["NormalizedNEES"]-1)
    result["MissionFlagExceeded"] = int(result["PositionPostOnsetRMSE_m"]>.20)
    result["NavigationP99GateExceeded"] = int(result["P99Time_ms"]>=10)
    result["NavigationHistoryGateExceeded"] = int(result["PeakBufferBytes"]>2**21)
    result["NavigationDeadlineOverrun"] = int(result["DeadlineMisses"]>0)
    return result


def verify():
    individual, values = {}, {}
    for path in sorted((out/"runs").glob("*.csv")):
        r, = rows(path)
        assert r["ID"] not in individual
        individual[r["ID"]] = r
        values[r["ID"]] = derive(r) if bern(r,"Completed") else {}
        values[r["ID"]].update(RunFailure=int(not bern(r,"Completed")),
                                NumericalInstability=int(r["FailureKind"]=="NumericalInstability"))
    scheduled = rows(manifest / "jobs.csv")
    pairvals = defaultdict(list)
    n_pair_rows = 0
    with (ANALYSIS / "paired_seeds.csv").open(newline="") as stream:
        for r in csv.DictReader(stream):
            seed, metric, p, c = int(r["Seed"]), r["Metric"], r["Profile"], r["Contrast"]
            a,b = c.split("-")
            names = [f"eval_v1_{seed}_{p}_{arm}" for arm in (a,b)]
            assert names == [r["CandidateID"],r["ReferenceID"]]
            name = metric.removesuffix("_Ratio")
            x,y = [values[key].get(name,math.nan) for key in names]
            included = math.isfinite(x) and math.isfinite(y) and (metric==name or y>0)
            assert int(r["Included"]) == included
            check(r["CandidateValue"],x)
            check(r["ReferenceValue"],y)
            v = (x-y if name==metric else x/y) if included else math.nan
            check(r["Value"],v)
            if included:
                pairvals[p,c,metric].append((seed,v,names))
            n_pair_rows += 1
    summaries = rows(ANALYSIS/"paired_contrasts.csv")
    by_key = {}
    primary_ci = 0
    for r in summaries:
        key = tuple(r[k] for k in ("Profile","Contrast","Metric"))
        assert key not in by_key
        by_key[key] = r
        src = pairvals[key]
        assert len(src)==int(r["Finite"]) and int(r["Planned"])==30
        assert r["FiniteSeeds"].split()==[str(s) for s,_,_ in src]
        if not src:
            assert all(not r[k] for k in ("Mean","Median","Min","Max","Lower95","Upper95"))
            continue
        v=[x for s,x,n in src]
        for k,op in (("Mean",mean),("Median",median),("Min",min),("Max",max)):
            check(r[k],op(v))
        for x,label in ((min(v),"Min"),(max(v),"Max")):
            assert r[label+"Seeds"].split()==[str(s) for s,vv,n in src if vv==x]
            assert r[label+"IDs"].split()==["/".join(n) for s,vv,n in src if vv==x]
        if key[2] in PRIMARY:
            lo,hi = sample_ci(v,*key)
            check(r["Lower95"],lo)
            check(r["Upper95"],hi)
            primary_ci+=1
    arms=rows(ANALYSIS/"arm_distributions.csv")
    for r in arms:
        ids=[f'eval_v1_{s}_{r["Profile"]}_{r["Arm"]}' for s in range(9201,9231)]
        sample=[(i,values[i].get(r["Metric"],math.nan)) for i in ids]
        finite=[(i,x) for i,x in sample if math.isfinite(x)]
        assert len(finite)==int(r["Finite"])
        if not finite: continue
        v=[x for i,x in finite]
        for k,op in (("Mean",mean),("Median",median),("Min",min),("Max",max)):
            check(r[k],op(v))
        for x,label in ((min(v),"Min"),(max(v),"Max")):
            assert r[label+"IDs"].split()==[i for i,vv in finite if vv==x]
    z=NormalDist().inv_cdf(.975)
    rates=rows(ANALYSIS/"event_rates.csv")
    for r in rates:
        name=r["Event"]
        ids=[f'eval_v1_{s}_{r["Profile"]}_{r["Arm"]}' for s in range(9201,9231)]
        v=[values[i][name] for i in ids if name in values[i]]
        k,n=sum(v),len(v)
        assert int(r["Events"])==k and int(r["Known"])==n
        check(r["ScheduledLower"],k/len(ids))
        check(r["ScheduledUpper"],(k+len(ids)-n)/len(ids))
        if n:
            center=(k+z*z/2)/(n+z*z)
            half=z*math.sqrt(k*(n-k)/n+z*z/4)/(n+z*z)
            check(r["WilsonLower95"],max(0,center-half))
            check(r["WilsonUpper95"],min(1,center+half))
    ids={j["ID"] for j in scheduled}
    assert set(individual)==ids
    actual=rows(ANALYSIS/"reconciliation.csv")
    assert {r["ID"] for r in actual}==ids and len(actual)==1200
    nav=rows(ANALYSIS/"navigation_gates.csv")
    for row in nav:
        r=individual[row["ID"]]
        ok=bern(r,"Completed")
        p99=ok and float(r["P99Time_ms"])<10
        hist=ok and float(r["PeakBufferBytes"])<=2**21
        nominal=p99 and hist
        zero=ok and float(r["DeadlineMisses"])==0
        assert [int(row[k]) for k in ("P99Pass","LogicalHistoryPass","NavigationGatePass","ObservedDeadlineFeasibilityPass")]==[p99,hist,nominal,nominal and zero]
    controls=rows(ANALYSIS/"negative_controls.csv")
    assert len(controls)==180
    for r in controls:
        a,b=[individual[r[k]] for k in ("ArrivalID","ReplayID")]
        assert a["RawMAT"]!=b["RawMAT"] and a["OverrunsCSV"]!=b["OverrunsCSV"]
        if all(bern(x,"Completed") for x in (a,b)):
            same=a["TrajectorySHA256"]==b["TrajectorySHA256"]
            assert (r["Status"]=="Equal")==same
    print(f"Validated {n_pair_rows} seed/contrast/metric rows, {len(summaries)} paired summaries, "
          f"{primary_ci} independently recomputed bootstrap intervals, {len(arms)} arm distributions, "
          f"{len(rates)} event rates, {len(nav)} run timing gates and {len(controls)} zero-delay controls.")


if __name__=="__main__":
    verify()
