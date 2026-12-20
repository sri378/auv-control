function [c,sc,plant,m] = stage_c_case(arm,profile)
version = "StageAGuarded";
if arm=="A", version="V1"; end
c=performance_config(version);
healthy=ismember(profile,["Healthy","HealthyActuator","Outage"]);
condition="E";
if healthy, condition="A"; end
[sc,plant]=performance_case(c,condition);
levels=zeros(1,4);
c.stageC=struct('arm',string(arm),'maxAge',.70,'outages',zeros(0,3));
if profile=="Outage", c.stageC.outages=[12 18 0]; end
if ismember(profile,["HealthyActuator","Actuator","Compound"]), levels(2)=3; end
if ismember(profile,["Delay","Loss","Transport","Compound"]), levels(4)=3; end
if profile=="HydroCurrent", levels([1,3])=3; end
m=mismatch_spec(levels);
if profile=="Loss", m.delay_s(:)=0; end
if profile=="Delay", m.loss(:)=0; end
assert(any(profile==["Healthy","Matched","HealthyActuator","Actuator","Delay", ...
    "Loss","Transport","HydroCurrent","Compound","Outage"]));
if any(arm==["C","D","E"])
    sc.adaptive=false;
    c.ekf.faultAware=false;
    c.ekf.healthUncertainty=false;
end
end
