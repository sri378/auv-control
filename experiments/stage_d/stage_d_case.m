function [c,scenario,plant,mismatch,experiment] = stage_d_case(job)
base = job.Profile;
if ~ismember(base,["Matched","Actuator","Compound"]), base = "Matched"; end
if ~job.Fault && base=="Matched", base = "Healthy"; end
if ~job.Fault && base=="Actuator", base = "HealthyActuator"; end
[c,scenario,plant,mismatch] = stage_c_case(job.Arm,base);
scenario.fault = job.Fault;
scenario.dropout = job.Fault;
c.obs.trace = true;
c.alloc.probeAmplitude = job.Probe_N;
experiment = struct('offlineTruthControl',job.OfflineTruthControl);
switch job.Profile
    case {"Lag","DeadZone","Exponent"}
        mismatch = mismatch_spec([0 3 0 0]);
        if job.Profile~="Lag", mismatch.lagIncrement(:)=0; end
        if job.Profile~="DeadZone", mismatch.deadZone=0; end
        if job.Profile~="Exponent", mismatch.exponent=1; end
    case "Combined"
        mismatch = mismatch_spec([3 3 3 3]);
end
assert(~scenario.adaptive && ~c.ekf.faultAware);
end
