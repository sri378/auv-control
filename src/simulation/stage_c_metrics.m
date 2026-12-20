function row = stage_c_metrics(log,c)
inertial=ismember(c.stageC.arm,["D","E"]);
tick=log.imuEpoch;
% Select IMU metric epochs
base=log;
base.sensor(1,:)=tick;
b=benchmark_metrics(base,c);
keep={'PositionRMSE_m','PositionPostOnsetRMSE_m','MaximumDeviation_m','AttitudeRMSE_deg', ...
    'EstPositionRMSE_m','AbsoluteProducedThrust_Ns','SquaredProducedThrust_N2s', ...
    'CommandVariationRMS_Nps','Saturated_pct','AboveAllocationResidualThreshold_pct', ...
    'NormalizedWrenchRMSE','Runtime_s'};
row=rmfield(b,setdiff(fieldnames(b),keep));
dof=18-3*inertial;
row.NormalizedNEES=mean(log.nees(tick))/dof;
row.NEES95=coverage(log.nees(tick),dof);
e=log.physicalError(:,tick);
labels=["Position","Velocity","Attitude","AccelBias","GyroBias"];
for j=1:5
    row.(labels(j)+"ErrorRMS")=sqrt(mean(sum(e(3*j-2:3*j,:).^2,1)));
    if j<=3
        v=log.commonNEES(j,tick);
        row.(labels(j)+"NEES")=mean(v);
        row.(labels(j)+"NEES95")=coverage(v,3);
    end
end
labels=["DVL","Depth","USBL"];
for j=1:3
    ix=log.sensor(j+1,:);
    v=log.nis(j+1,ix);
    dim=3-2*(j==2);
    row.(labels(j)+"Packets")=sum(ix);
    row.(labels(j)+"NIS")=mean(v);
    row.(labels(j)+"NIS95")=coverage(v,dim);
    for a=1:dim
        z=reshape(log.rawInnovation(a,j,ix),[],1);
        r=nan;
        if numel(z)>2
            rho=corrcoef(z(1:end-1),z(2:end)); r=rho(1,2);
        end
        row.(labels(j)+"Lag1Axis"+a)=r;
    end
end
row.SquaredCommand_N2s=trapz(log.time,sum(log.command.^2,1));
row.AllocationShortfallRMS=sqrt(mean(log.allocationResidual.^2));
i=find(log.faultIndex~=0,1); latched=~isempty(i);
healthy=~log.case.fault;
pre=latched && log.time(i)<log.case.faultTime;
correct=latched && ~healthy && ~pre && log.faultIndex(i)==log.case.faultIndex;
row.HealthyAlarm=healthy && latched;
row.PreOnsetLatch=~healthy && pre;
row.CorrectIsolation=correct;
row.WrongIsolation=~healthy && latched && ~pre && ~correct;
row.MissedIsolation=~healthy && ~latched;
row.UnresolvedCandidate=~latched && any(log.shadowCandidate(tick)>0);
row.CorrectDelay_s=nan;
if correct, row.CorrectDelay_s=log.time(i)-log.case.faultTime; end
row.Revisions=0;
if latched, row.Revisions=sum(diff(log.faultIndex(i:end))~=0); end
times=sort(log.estimatorTime(tick)); nr=numel(times);
row.MeanTime_ms=1e3*mean(times);
row.P95Time_ms=1e3*times(ceil(.95*nr));
row.P99Time_ms=1e3*times(ceil(.99*nr));
row.MaxTime_ms=1e3*max(times);
row.DeadlineMisses=sum(times>c.period.imu*c.dt);
row.PeakBufferBytes=max(log.bufferBytes);
replay=log.replayTime(log.replayTime>0);
row.ReplayCalls=numel(replay);
row.ReplayMean_ms=1e3*mean(replay);
row.ReplayMax_ms=max([0,1e3*replay]);
end
function value=coverage(x,dof)
limits=2*gammaincinv([.025,.975],dof/2);
value=mean(x>=limits(1) & x<=limits(2));
end
