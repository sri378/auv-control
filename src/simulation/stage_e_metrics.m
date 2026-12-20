function row = stage_e_metrics(log,c)
row = stage_c_metrics(log,c);
post = log.time>=log.case.faultTime;
early = post & log.time<log.case.faultTime+5;
late = log.time>=log.case.faultTime+10;
position = log.trackingError(1:3,:);
row.TransientRMSE_m = magnitude_rms(position(:,early));
row.LateRMSE_m = magnitude_rms(position(:,late));
row.AllocationErrorRMS = sqrt(mean(log.allocationResidual(post).^2));
row.CompensationScaledRMS = magnitude_rms(log.compensationWrench(:,post)./c.alloc.scale);
row.IntegralScaledRMS = magnitude_rms(log.integralWrench(:,post)./c.alloc.scale);
row.ActuatorDisturbanceScaledRMS = magnitude_rms(log.actuatorDiscrepancy(:,post)./c.alloc.scale);
row.ActuatorResidualAfterCompensationRMS = magnitude_rms( ...
    (log.actuatorDiscrepancy(:,post)+log.compensationWrench(:,post))./c.alloc.scale);
row.RegulatorMean_ms = 1000*mean(log.controlTime,'omitnan');
row.RegulatorMax_ms = 1000*max(log.controlTime,[],'omitnan');
control = post & isfinite(log.controlTime);
row.CompensationBoundFraction = mean(vecnorm(log.compensationWrench(:,control)./c.alloc.scale)>.6-1e-10);
if isfield(log,'dobTruthCorrection')
    row.DisturbanceEstimationRMS = magnitude_rms( ...
        (log.compensationWrench(:,control)-log.dobTruthCorrection(:,control))./c.alloc.scale);
else
    row.DisturbanceEstimationRMS = NaN;
end
end

function y = magnitude_rms(x)
y = sqrt(mean(sum(x.^2,1)));
end
