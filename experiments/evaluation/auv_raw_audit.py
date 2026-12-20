"""Re-score individual retained plant and estimator logs without MATLAB/tooling."""
import argparse
import math
import warnings
from pathlib import Path
import numpy as np
with warnings.catch_warnings():
    warnings.simplefilter("ignore")
    from scipy.io import loadmat
    from scipy.spatial.transform import Rotation
    from scipy.stats import chi2
from auv_holdout_audit import rows, number, bern, out, manifest, base

mu = np.mean
def magnitude_rms(series):
    return float(np.sqrt(mu(np.sum(series**2,axis=0))))

def audit_row(row):
    data=loadmat(row["RawMAT"],variable_names=["log"],simplify_cells=True)["log"]
    t=data["time"]
    imu=np.asarray(data["imuEpoch"],bool)
    p=row["Profile"]
    a=row["Arm"]
    iseskf=a in {"arrival","replay","final"}
    fault=p in ("FaultOnly","FaultActuator","Combined")
    assert np.array_equal(t,np.arange(8001)*.005)
    assert np.array_equal(imu,np.arange(8001)%2==0)
    truth, est, ref=data["truth"],data["estimate"],data["reference"]
    assert np.isfinite(truth).all() and np.isfinite(est).all()
    assert max(np.abs(truth[4]))<1.2 and max(np.abs(est[4]))<1.2
    expected_eff=np.ones_like(data["trueHealth"])
    if fault: expected_eff[1,3000:]=.30
    assert np.allclose(expected_eff,data["trueHealth"],rtol=0,atol=1e-15)
    if a!="historical":
        assert np.all(data["navigationHealth"]==1) and np.all(data["probeAmplitude"]==0)
    if a=="final":
        assert np.all(data["compensationWrench"]==0)
        assert np.max(np.linalg.norm(data["integralWrench"]/np.array([100,100,100,40,40,70])[:,None],axis=0))<=.6+1e-12
    # Rebuild physical errors from the truth/estimate coordinate histories.
    r_truth=Rotation.from_euler("ZYX",truth[[5,4,3]][:,imu].T)
    r_est=Rotation.from_euler("ZYX",est[[5,4,3]][:,imu].T)
    velocity=r_truth.apply(truth[6:9,imu].T)-r_est.apply(est[6:9,imu].T)
    attitude=(r_est.inv()*r_truth).as_rotvec()
    epos=truth[:3]-est[:3]
    phys=np.vstack((epos[:,imu],velocity.T,attitude.T,truth[12:18,imu]-est[12:18,imu]))
    assert np.allclose(phys,data["physicalError"][:,imu],rtol=1e-12,atol=4e-13)
    track=truth[:3]-ref[:3]
    tr_att=(truth[3:6]-ref[3:6]+np.pi)%(2*np.pi)-np.pi
    produced=data["produced"]
    command=data["command"]
    high=np.repeat([145,115],4)[:,None]
    low=-np.repeat([105,85],4)[:,None]
    d=dict(PositionRMSE_m=magnitude_rms(track),PositionPostOnsetRMSE_m=magnitude_rms(track[:,t>=15]),
        TransientRMSE_m=magnitude_rms(track[:,(t>=15)&(t<20)]),LateRMSE_m=magnitude_rms(track[:,t>=25]),
        EstPositionRMSE_m=magnitude_rms(epos),PositionErrorRMS=magnitude_rms(epos[:,imu]),
        VelocityErrorRMS=magnitude_rms(velocity.T),AttitudeErrorRMS=magnitude_rms(attitude.T),
        AttitudeRMSE_deg=np.rad2deg(magnitude_rms(tr_att)),MaximumDeviation_m=max(np.linalg.norm(track,axis=0)),
        Saturated_pct=100*mu((command>=high-1e-8)|(command<=low+1e-8)),
        SquaredProducedThrust_N2s=np.trapz(np.sum(produced**2,axis=0),t),
        SquaredCommand_N2s=np.trapz(np.sum(command**2,axis=0),t),
        CommandVariationRMS_Nps=np.sqrt(mu((np.diff(command[:,::4],axis=1)/.02)**2)),
        NormalizedWrenchRMSE=magnitude_rms((data["wrench"]-data["actualWrench"])/np.array([100,100,100,40,40,70])[:,None]))
    assert d["MaximumDeviation_m"]<10
    def health(values,df,prefix,quantity):
        tag=prefix+quantity
        bounds=chi2.ppf([.025,.95,.975],df)
        d[tag+"95"]=mu((values>=bounds[0])&(values<=bounds[2]))
        d[prefix+("NEES" if not prefix else "")+"Ellipsoid95"]=mu(values<=bounds[1])
        return mu(values)
    dim=15 if iseskf else 18
    d["NormalizedNEES"]=health(data["nees"][imu],dim,"","NEES")/dim
    for k,label in enumerate(("Position","Velocity","Attitude")):
        d[label+"NEES"]=health(data["commonNEES"][k,imu],3,label,"NEES")
    # The envelope's physical identity can be reconstructed for all accepted packets;
    # historical, zero-delay raw buffers use the -1 sentinel until transport is active.
    ids=[]
    for k,(label,df,stride,delta) in enumerate(zip(("DVL","Depth","USBL"),(3,1,3),(10,20,100),(24,16,120))):
        mask=np.asarray(data["sensor"][k+1],bool)
        arr=np.flatnonzero(mask)
        delay=delta if p in ("Transport","Combined") else 0
        acq=arr-delay
        assert np.all(acq>=0) and np.all(acq%stride==0) and np.all(np.diff(acq)>0)
        age=data["deliveryAge_s"][k,mask]
        if np.any(age<0): assert a=="historical" and delay==0 and np.all(age==-1)
        else: assert np.allclose(age,delay*.005,rtol=0,atol=1e-14)
        ids.extend((3*acq+(k+1)).tolist())
        d[label+"Packets"]=len(arr)
        d[label+"NIS"]=health(data["nis"][k+1,mask],df,label,"NIS")
    assert len(ids)==len(set(ids))
    latch=np.flatnonzero(data["faultIndex"]!=0)
    first=int(latch[0]) if len(latch) else -1
    if first>=0: assert np.all(data["faultIndex"][first:]==data["faultIndex"][first])
    correct=fault and first>=3000 and data["faultIndex"][first]==2
    d.update(HealthyAlarm=int(not fault and first>=0),PreOnsetLatch=int(fault and 0<=first<3000),
        CorrectIsolation=int(correct),WrongIsolation=int(fault and first>=3000 and not correct),
        MissedIsolation=int(fault and first<0),UnresolvedCandidate=int(first<0 and np.any(data["shadowCandidate"][imu]>0)),
        CorrectDelay_s=t[first]-15 if correct else np.nan)
    times=data["estimatorTime"][imu]*1000
    replay_t=data["replayTime"][imu]
    assert np.all(np.isfinite(times)) and np.all(times>=0)
    ordered=np.sort(times)
    d.update(MeanTime_ms=mu(times),P95Time_ms=ordered[math.ceil(.95*len(times))-1],
        P99Time_ms=ordered[math.ceil(.99*len(times))-1],MaxTime_ms=max(times),
        DeadlineMisses=int(np.sum(times>10)),PeakBufferBytes=np.max(data["bufferBytes"]),ReplayCalls=int(np.sum(replay_t>0)))
    over=rows(Path(row["OverrunsCSV"]))
    assert len(over)==d["DeadlineMisses"]
    assert all(s["ID"]==row["ID"] for s in over)
    assert np.allclose([float(s["Time_s"]) for s in over],t[imu][times>10],rtol=0,atol=2e-12)
    assert np.allclose([float(s["NavigationTime_ms"]) for s in over],times[times>10],rtol=1e-12,atol=1e-12)
    for k,v in d.items():
        value=number(row,k)
        if math.isnan(v): assert math.isnan(value), (row["ID"],k,value)
        else: assert math.isclose(v,value,abs_tol=1e-12,rel_tol=1e-11), (row["ID"],k,v,value)
    return len(d),len(ids)

if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("ids", nargs="*")
    cli.add_argument("--all", action="store_true")
    args = cli.parse_args()
    if args.all == bool(args.ids):
        cli.error("Specify --all or one or more explicit evaluation IDs")
    if args.all:
        paths = [base/job["ExpectedCSV"] for job in rows(manifest/"jobs.csv")]
        assert len(paths)==1200 and set(paths)==set(out.glob("runs/*.csv"))
    else:
        paths = [out/"runs"/(job_id+".csv") for job_id in args.ids]
    count = packets = failed = metrics = 0
    for path in paths:
        row, = rows(path)
        if not bern(row,"Completed"):
            assert row["FailureKind"] and row["Failure"]
            failed += 1
            continue
        metrics, observed = audit_row(row)
        count += 1
        packets += observed
    print(f"Reconstructed {metrics} scalar metrics in {count} independently retained histories, "
          f"including {packets} delivered aiding records. Failed rows: {failed}.")
