function c = performance_config(version)
c = config;
if version=="StageA"
    c = performance_config("V6");
    c.obs.persistence = 3;
    return
end
if version=="StageAGuarded"
    c = performance_config("StageA");
    c.obs.minLoss = 0.23;
    return
end
if version=="V0" || version=="V1", return, end
c.ekf.faultAware = true;
if version=="V2", return, end
c.obs.refineHealth = true;
if version=="V3", return, end
if version=="V3Q"
    c.ekf.healthUncertainty = true;
    return
end
assert(ismember(version,["V4","Full","Reduced","Zero","Fast","FastQ","V5","V6","LowGain","HighGain","OuterGain"]));
c.alloc.effort = 0.022;
c.alloc.variation = 0.28;
c.alloc.probePenalty = 0.23;
c.alloc.probeAfter = 4;
if version=="Full", c.alloc.probeAfter = 20; end
if version=="Reduced", c.alloc.probeAmplitude = 12; end
if version=="Zero"
    c.alloc.probeAmplitude = 0;
    c.alloc.probeAfter = 0;
end
if ismember(version,["Fast","FastQ","LowGain","HighGain","OuterGain","V6"])
    c.obs.persistence = 2;
    c.obs.minLoss = 0.18;
end
if ismember(version,["FastQ","V6"]), c.ekf.healthUncertainty = true; end
if version=="LowGain", factors = [0.90,0.90,0.80];
elseif version=="HighGain", factors = [1.10,1.10,1.20];
elseif ismember(version,["OuterGain","V5","V6"]), factors = [1.20,1.15,0.90];
else, factors = [1,1,1];
end
c.positionGain = factors(1)*c.positionGain;
c.attitudeGain = factors(2)*c.attitudeGain;
c.velocityGain = factors(3)*c.velocityGain;
end
