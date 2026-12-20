function diagnose_robustness()
% Trace the strongest single-family and combined conditions after scoring.
out = fullfile('results','robustness');
raw = readtable(fullfile(out,'runs.csv'),'TextType','string');
summary = {};
traces = {};
decisions = {};
for family = ["Hydrodynamics","Actuator","Current","Sensors","Combined"]
    eligible = raw.Severity==3 & raw.Family==family & raw.Condition=="E" & ...
        raw.Version=="StageAGuarded" & raw.Completed==1;
    sample = raw(eligible,:);
    if isempty(sample), continue, end
    sample = sortrows(sample,{'FalseAlarm','WrongIsolation','MissedDetection','PositionPostOnsetRMSE_m'},'descend');
    matched = raw(raw.Family==family & raw.Severity==3 & raw.Condition=="E" & ...
        raw.Seed==sample.Seed(1) & raw.Completed==1,:);
    for j = 1:height(matched)
        record(matched(j,:));
    end
end
alarm = raw(raw.FaultInjected==0 & raw.FalseAlarm==1 & raw.Completed==1,:);
if ~isempty(alarm)
    alarm = sortrows(alarm,{'Severity','DetectionDelay_s','Seed'},{'descend','ascend','ascend'});
    j = 1;
    matched = raw(raw.Family==alarm.Family(j) & raw.Severity==alarm.Severity(j) & ...
        raw.Condition==alarm.Condition(j) & raw.Seed==alarm.Seed(j) & raw.Completed==1,:);
    for j = 1:height(matched)
        record(matched(j,:));
    end
end
writetable(vertcat(summary{:}),fullfile(out,'mechanism_summary.csv'));
writetable(vertcat(traces{:}),fullfile(out,'mechanism_traces.csv'));
writetable(vertcat(decisions{:}),fullfile(out,'mechanism_decisions.csv'));

    function record(spec)
        [c,scenario,p,m] = robustness_case(spec);
        c.obs.trace = true;
        log = simulate_case(c,scenario,spec.Seed,p,false,m);
        assert_complete_log(log);
        metrics = benchmark_metrics(log,c);
        assert(metrics.DetectedThruster==spec.DetectedThruster && ...
            abs(metrics.PositionRMSE_m-spec.PositionRMSE_m)<1e-10);
        imu = find(log.sensor(1,:));
        isPost = log.time(imu)>=scenario.faultTime;
        positionError = vecnorm(log.trackingError(1:3,imu));
        estError = vecnorm(log.estimationError(1:3,imu));
        force = log.modelWrench(:,imu)-log.actualWrench(:,imu);
        residual = vecnorm(log.observerResidual(:,imu)./c.obs.scale);
        moment = vecnorm(force(4:6,:));
        pre = vecnorm(force(1:3,:));
        shaft = log.produced(:,imu)./log.trueHealth(:,imu);
        shaftError = vecnorm(shaft-log.shaftEstimate(:,imu));
        age = -ones(3,numel(imu));
        age(log.sensor(2:4,imu)) = 0;
        if isfield(log,'deliveryAge_s'), age = log.deliveryAge_s(:,imu); end
        key = spec(:,{'Family','Severity','Condition','Seed','Version'});
        summary{end+1} = [key,table(log.detection,metrics.DetectedThruster, ...
            sum(log.sensor(:,imu),2)',mean(residual(~isPost)),max(log.score(log.time<scenario.faultTime)), ...
            sqrt(mean(pre(~isPost).^2)),sqrt(mean(pre(isPost).^2)), ...
            sqrt(mean(moment(~isPost).^2)),sqrt(mean(moment(isPost).^2)), ...
            sqrt(mean(shaftError(~isPost).^2)),sqrt(mean(shaftError(isPost).^2)), ...
            'VariableNames',{'FirstLatch_s','LatchedThruster','PacketCounts_IMU_DVL_Depth_USBL', ...
            'PreOnsetMeanResidual','PreOnsetMaxScore','PreOnsetForceModelRMSE_N','PostOnsetForceModelRMSE_N', ...
            'PreOnsetMomentModelRMSE_Nm','PostOnsetMomentModelRMSE_Nm','PreOnsetShaftRMSE_N','PostOnsetShaftRMSE_N'})];
        ii = 1:10:numel(imu);
        traces{end+1} = [key(ones(numel(ii),1),:), ...
            table(log.time(imu(ii))',positionError(ii)',estError(ii)',log.nees(imu(ii))', ...
            pre(ii)',moment(ii)',residual(ii)',log.faultIndex(imu(ii))',age(:,ii)', ...
            'VariableNames',{'Time_s','TrackingError_m','EstimationError_m','NEES', ...
             'ForceModelError_N','MomentModelError_Nm','ScaledObserverResidual','LatchedThruster','DeliveryAge_s'})];
        d = log.observerDecisions;
        cols = ["Time_s","Winner","Candidate","Streak","Latched","Score","Gap","SigmaMin","ProbeAmplitude_N", ...
            "ScoreT"+(1:8),"LossT"+(1:8),"HealthT2","HealthT3"];
        decisions{end+1} = [key(ones(size(d,1),1),:),array2table(d,'VariableNames',cols)];
    end
end
