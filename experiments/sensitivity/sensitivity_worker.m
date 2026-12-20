function sensitivity_worker(shard,out)
cleanup = sensitivity_driver(); %#ok<NASGU>
assert(maxNumCompThreads==1);
fprintf('%s | worker %d | %s\n',version,shard,computer);
if shard==0
    [c,sc,p,m,e] = final_case("Healthy");
    c.duration = .21;
    native = simulate_case(c,sc,750201,p,false,m,e);
    wrapped = simulate_sensitivity(c,sc,750201,p,false,m,e);
    ignore = {'estimatorTime','controlTime','replayTime','runtime'};
    assert(isequaln(rmfield(native,ignore),rmfield(wrapped,[ignore,{'admission'}])));
    c.stageC.arm = "D";
    arrival = simulate_sensitivity(c,sc,750201,p,false,m,e);
    ignore = [ignore,{'bufferBytes'}];
    assert(isequaln(rmfield(wrapped,ignore),rmfield(arrival,ignore)));
    fprintf('PASS | Public matched driver and arrival/replay zero-delay equivalence.\n');
    return
end

jobs = readtable('results/sensitivity/jobs.csv','TextType','string','Delimiter',',');
jobs = jobs(jobs.Shard==shard,:);
for k=1:height(jobs)
    job = jobs(k,:);
    path = fullfile(out,'runs',job.ID+".csv");
    if isfile(path)
        old = readtable(path,'TextType','string','Delimiter',',');
        assert(height(old)==1 && old.ID==job.ID,'Sensitivity:Recover','Result ID invalid');
        continue
    end
    fprintf('START %s\n',job.ID);
    status = struct('Completed',true,'FailureID',"",'FailureMessage',"",'FailureTime_s',NaN);
    row = struct;
    try
        [c,sc,p,m,e] = final_case("Healthy");
        assert(c.stageC.maxAge==.7 && ~sc.fault && ~sc.adaptive && ~sc.dropout);
        assert(~c.ekf.faultAware && c.alloc.probeAmplitude==0 && ~e.offlineTruthControl);
        for key = ["accel","gyro","dvl","depth","usbl"]
            p.sensor.(key) = c.sensor.(key)*job.NoiseSD;
        end
        m.delay_s(3) = job.Delay_ms/1000;
        assert(~m.plantActive && all(m.loss==0) && all(m.delay_s(1:2)==0));
        if job.Mode=="arrival", c.stageC.arm = "D"; end
        log = simulate_sensitivity(c,sc,job.Seed,p,false,m,e);
        nonfinite = any(~isfinite([log.truth;log.estimate;log.command;log.produced]),1);
        unstable = vecnorm(log.trackingError(1:3,:))>=10 | ...
            abs(log.truth(5,:))>=1.2 | abs(log.estimate(5,:))>=1.2;
        failed = find(nonfinite | unstable,1);
        if ~isempty(failed)
            status.FailureTime_s = log.time(failed);
            error('Sensitivity:NumericalGuard','Numerical guard failed');
        end
        row = scores(log,c,job);
        mask = log.imuEpoch & log.estimatorTime>c.dt*c.period.imu;
        over = table(log.time(mask)',1000*log.estimatorTime(mask)', ...
            'VariableNames',{'Time_s','Navigation_ms'});
        publish(over,fullfile(out,'overruns',job.ID+".csv"));
    catch failure
        status.Completed = false;
        status.FailureID = string(failure.identifier);
        status.FailureMessage = string(failure.message);
        fprintf(2,'%s\n',getReport(failure,'extended','hyperlinks','off'));
    end
    result = [job,struct2table(status)];
    if status.Completed, result = [result,struct2table(row)]; end
    publish(result,path);
    fprintf('DONE %s %d\n',job.ID,status.Completed);
end
end

function row = scores(log,c,job)
row = stage_c_metrics(log,c);
ellipsoid = stage_c_ellipsoid_coverage(log,c);
for key = string(fieldnames(ellipsoid))'
    row.(key) = ellipsoid.(key);
end
row.MaxEstimation_m = max(vecnorm(log.estimationError(1:3,:)));
row.MissionFlag = row.PositionPostOnsetRMSE_m > .20;
row.NEESDistanceFromOne = abs(row.NormalizedNEES-1);
names = ["DVL","Depth","USBL"];
periods = [c.period.dvl,c.period.depth,c.period.usbl];
delays = [0,0,job.Delay_ms/1000];
for j=1:3
    delivered = log.deliveryAge_s(j,:)>=0;
    ages = log.deliveryAge_s(j,delivered);
    assert(all(abs(ages-delays(j))<1e-12));
    row.(names(j)+"Delivered") = nnz(delivered);
    row.(names(j)+"Accepted") = nnz(log.sensor(j+1,:));
    row.(names(j)+"TooOld") = nnz(ages > c.stageC.maxAge+1e-12);
    assert(row.(names(j)+"Delivered")==floor((c.duration-delays(j)+1e-12)/(c.dt*periods(j)))+1);
    assert(row.(names(j)+"Accepted")==nnz(delivered)-row.(names(j)+"TooOld"));
end
row.USBLMinAge_ms = 1000*min(ages);
row.USBLMaxAge_ms = 1000*max(ages);
row.USBLEndUndelivered = floor(c.duration/(c.dt*c.period.usbl))+1-row.USBLDelivered;
row.AdmissionOld = sum(log.admission(2,:));
row.InvalidPackets = sum(log.admission(3,:));
row.DuplicatePackets = sum(log.admission(4,:));
row.MaxReplaySteps = max(log.admission(5,:));
assert(row.AdmissionOld==row.USBLTooOld && row.InvalidPackets==0 && row.DuplicatePackets==0);
assert(sum(log.admission(1,:))==sum(log.sensor(2:4,:),'all'));
hash = java.security.MessageDigest.getInstance('SHA-256');
for key = ["truth","estimate","command","produced","nees","nis","commonNEES"]
    x = log.(key);
    x(x==0) = 0;
    x(isnan(x)) = NaN;
    hash.update(typecast(x(:),'int8'));
end
row.HistorySHA256 = lower(string(reshape(dec2hex(typecast(hash.digest(),'uint8'),2)',1,[])));
end

function publish(tableData,path)
temporary = path+".partial.csv";
writetable(tableData,temporary);
[ok,message] = movefile(temporary,path,'f');
assert(ok,'Sensitivity:Output','%s',message);
end
