function [row,decisions] = stage_d_metrics(log,c)
row = effort_timing_metrics(log,c);
d = log.observerDecisions;
names = ["Time_s","Winner","Candidate","Streak","Latched","Score","Gap","SigmaMin","Probe_N", ...
         "Score"+(1:8),"Loss"+(1:8),"Health2","Health3"];
decisions = array2table(d,'VariableNames',names);
prefault = log.imuEpoch & log.time>=c.obs.window & log.time<log.case.faultTime;
post = log.imuEpoch & log.time>=log.case.faultTime;
nominal = c.B*log.shaftEstimate;
nominalError = (nominal-log.actualWrench)./c.alloc.scale;
normalisedObserver = log.observerResidual./c.alloc.scale;
row.PrePhysicalWrenchRMS = rms_vector(nominalError(:,prefault));
row.PreObserverWrenchRMS = rms_vector(normalisedObserver(:,prefault));
physicalSamples = nominalError(:,log.imuEpoch);
physicalSamples(:,1) = 0; % The detector initializes without updating at epoch zero.
mix = 1-exp(-c.dt*c.period.imu/c.obs.filterTime);
filteredPhysical = zeros(size(nominalError));
filteredPhysical(:,log.imuEpoch) = filter(mix,[1,mix-1],physicalSamples,[],2);
row.PreObserverMinusPhysicalRMS = rms_vector(normalisedObserver(:,prefault)-filteredPhysical(:,prefault));
row.PostRequestErrorRMS = rms_vector((log.wrench(:,post)-log.actualWrench(:,post))./c.alloc.scale);
row.PostAllocationRMS = rms_vector((log.wrench(:,post)-c.B*log.command(:,post))./c.alloc.scale);
row.PostNominalShaftResponseRMS = rms_vector((c.B*log.command(:,post)-nominal(:,post))./c.alloc.scale);
row.PostPhysicalModelRMS = rms_vector(nominalError(:,post));
unscaled = log.produced(:,post)./log.trueHealth(:,post);
responseError = (c.B*(log.shaftEstimate(:,post)-unscaled))./c.alloc.scale;
effectivenessError = (c.B*(unscaled-log.produced(:,post)))./c.alloc.scale;
row.PostResponseMismatchRMS = rms_vector(responseError);
row.PostEffectivenessLossRMS = rms_vector(effectivenessError);
row.PostResponseLossCross = mean(sum(responseError.*effectivenessError,1));
row.PostCommonActualGain = slope(log.shaftEstimate(:,post),log.produced(:,post));
row.PreCommonActualGain = slope(log.shaftEstimate(:,prefault),log.produced(:,prefault));
delta = log.shaftEstimate(:,prefault)-log.produced(:,prefault);
u = log.command(:,prefault);
direction = log.shaftEstimate(:,prefault)>0;
% Apply the directional masks within the available pre-onset samples.
shaft = log.shaftEstimate(:,prefault);
actual = log.produced(:,prefault);
row.PreForwardGain = slope(shaft(direction),actual(direction));
row.PreReverseGain = slope(shaft(~direction),actual(~direction));
use = find(prefault);
du = log.command(:,use)-log.command(:,use-c.period.imu);
row.PreShaftErrorMagnitudeCorr = corr_finite(abs(delta(:)),abs(u(:)));
row.PreShaftErrorTransientCorr = corr_finite(abs(delta(:)),abs(du(:)));
pre = d(:,1) < log.case.faultTime;
after = d(:,1)>=log.case.faultTime+2;
row.PreMeanGap = mean(d(pre,7));
row.PreMeanScore = mean(d(pre,6));
row.PreMaxStreak = max([0;d(pre,4)]);
row.PreMeanSigmaMin = mean(d(pre,8));
row.PostMeanTrueRunnerUpGap = mean(d(after,11)-max(d(after,[10,12:17]),[],2));
row.PostTrueWinnerFraction = mean(d(after,2)==log.case.faultIndex);
row.FinalTrueThrusterHealth = log.health(log.case.faultIndex,end);
row.FinalHealthBiasRMS = sqrt(mean((log.health(:,end)-log.trueHealth(:,end)).^2));
end
function y = rms_vector(x)
y = sqrt(mean(sum(x.^2,1)));
end
function y = slope(x,z)
y = sum(x.*z,'all')/max(eps,sum(x.^2,'all'));
end
function y = corr_finite(x,z)
R = corrcoef(x,z);
y = R(1,2);
end
