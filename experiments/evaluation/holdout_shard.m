function holdout_shard(shard, session)
arguments
    shard (1,1) double {mustBeMember(shard,0:4)}
    session (1,1) string
end
root = "results/evaluation";
frozen = jsondecode(fileread('manifests/evaluation/freeze.json'));
jobs = readtable('manifests/evaluation/jobs.csv','Delimiter',',','TextType','string');
provenance = struct('SourceCommit',string(frozen.SourceCommit), ...
    'SourceTree',string(frozen.SourceTree), ...
    'ConfigurationSHA256',string(frozen.ConfigurationSHA256));
if shard==0
    smoke(jobs,provenance);
    return
end
jobs = jobs(jobs.Shard==shard,:);
assert(height(jobs)==300 && numel(unique(jobs.ID))==300 && all(jobs.RequiresExecution==1));
sessions = split(session,"/");
attempt = sessions(end)+"_shard"+shard;
ledger = session+"/shard_"+shard+"_attempts.tsv";
fprintf('MATLAB %s | %s | shard %d | %d jobs\n',version,computer,shard,height(jobs));
assert(maxNumCompThreads==1,'AUV:Threads','Run each worker with -singleCompThread.');
for k = 1:height(jobs)
    job = jobs(k,:);
    id = job.ID;
    destination = root+"/runs/"+id+".csv";
    assert(destination==job.ExpectedCSV);
    if isfile(destination)
        continue
    end
    record(ledger,id,"pending",attempt);
    rawPath = root+"/raw/"+id+".mat";
    if isfile(rawPath)
        payload = load(rawPath);
        assert(isequaln(payload.job,job) && isequaln(payload.provenance,provenance), ...
            'AUV:HoldoutRecovery','Existing raw result does not match %s.',id);
    else
        payload = execute(job,provenance,attempt);
        publish_mat(payload,rawPath,session,shard);
    end
    [status,metrics] = exports(payload,rawPath,root,session,shard);
    row = [job,struct2table(provenance),struct2table(status)];
    if status.Completed, row = [row,struct2table(metrics)]; end
    publish_csv(row,destination,session,shard);
    record(ledger,id,"published",payload.attempt);
    fprintf('%d/%d %s completed=%d %s\n',k,height(jobs),id,status.Completed,status.FailureIdentifier);
end
end

function smoke(jobs,provenance)
root = string(tempname);
mkdir(root);
cleanup = onCleanup(@() rmdir(root,'s')); %#ok<NASGU>
mkdir(root+"/overruns");
mkdir(root+"/tapes");
hash = strings(1,2);
for arm = ["historical","model","arrival","replay","final"]
    job = jobs(find(jobs.Arm==arm & jobs.Profile=="Healthy",1),:);
    job.Seed = 750201;
    job.ID = "smoke_"+arm;
    payload = execute(job,provenance,"public_smoke",true);
    raw = root+"/"+job.ID+".mat";
    publish_mat(payload,raw,root,0);
    [status,metrics] = exports(load(raw),raw,root,root,0);
    assert(status.Completed && isfinite(metrics.PositionRMSE_m));
    if arm=="arrival", hash(1) = status.TrajectorySHA256; end
    if arm=="replay", hash(2) = status.TrajectorySHA256; end
    if arm=="final"
        data = load(status.TapeMAT,'tape');
        assert(isfield(data.tape,'initialState') && data.tape.packets{1}.tick==0);
    end
end
assert(strlength(hash(1))==64 && hash(1)==hash(2));
fprintf('PASS | Public smoke completed five arms, atomic raw outputs, hash and tape.\n');
end

function payload = execute(job,provenance,attempt,smokeRun)
if nargin<4, smokeRun = false; end
payload = struct('job',job,'provenance',provenance,'attempt',attempt, ...
    'log',[],'config',[],'failureKind',"",'failureIdentifier',"",'failureMessage',"", ...
    'failureReport',"",'failureTime_s',NaN,'captureTape',false, ...
    'started',timestamp(),'ended',"");
phase = "ConfigurationError";
try
    [c,scenario,plant,mismatch,experiment] = evaluation_case(job.Arm,job.Profile);
    if smokeRun, c.duration = .8; end
    payload.config = c;
    payload.captureTape = job.Arm=="final" && (smokeRun || (ismember(job.Seed,9201:9203) && ...
        ismember(job.Profile,["Healthy","Transport","Combined"])));
    if payload.captureTape, experiment.captureNav = true; end
    phase = "SimulationError";
    log = simulate_case(c,scenario,job.Seed,plant,false,mismatch,experiment);
    if payload.captureTape
        log.navTape.initialState = eskf('init',log.navTape.params);
    end
    payload.log = log;
    [badTick,identifier] = unstable_epoch(log);
    if ~isempty(badTick)
        payload.failureTime_s = log.time(badTick);
        error(identifier,'Numerical guard failed at %.6f s.',payload.failureTime_s);
    end
catch failure
    payload.failureKind = phase;
    numericErrors = ["AUV:Nonfinite","AUV:Unstable","AUV:Covariance", ...
        "AUV:StageCCovariance","AUV:StageCState","stage_c_replay:IMU"];
    if ismember(string(failure.identifier),numericErrors), payload.failureKind = "NumericalInstability"; end
    payload.failureIdentifier = string(failure.identifier);
    payload.failureMessage = string(failure.message);
    payload.failureReport = string(getReport(failure,'extended','hyperlinks','off'));
    fprintf(2,'%s %s\n',job.ID,payload.failureReport);
end
payload.ended = timestamp();
end

function [k,id] = unstable_epoch(log)
nonfinite = any(~isfinite([log.truth;log.estimate;log.command;log.produced]),1);
unstable = vecnorm(log.trackingError(1:3,:))>=10 | abs(log.truth(5,:))>=1.2 | ...
    abs(log.estimate(5,:))>=1.2;
k = find(nonfinite | unstable,1);
id = 'AUV:Unstable';
if ~isempty(k) && nonfinite(k), id = 'AUV:Nonfinite'; end
end

function [status,metrics] = exports(payload,rawPath,root,session,shard)
status = struct('Completed',payload.failureKind=="",'FailureKind',payload.failureKind, ...
    'FailureIdentifier',payload.failureIdentifier,'Failure',payload.failureMessage, ...
    'FailureTime_s',payload.failureTime_s,'AttemptID',payload.attempt, ...
    'RawMAT',rawPath,'TapeMAT',"",'OverrunsCSV',"",'TrajectorySHA256',"", ...
    'StartedUTC',payload.started,'EndedUTC',payload.ended);
metrics = struct;
if ~status.Completed, return; end
log = payload.log;
c = payload.config;
id = payload.job.ID;
metrics = stage_c_metrics(log,c);
ellipsoid = stage_c_ellipsoid_coverage(log,c);
for name = string(fieldnames(ellipsoid))'
    metrics.(name) = ellipsoid.(name);
end
post = log.time>=log.case.faultTime;
early = post & log.time<log.case.faultTime+5;
late = log.time>=log.case.faultTime+10;
positionSquared = sum(log.trackingError(1:3,:).^2,1);
metrics.TransientRMSE_m = sqrt(mean(positionSquared(early)));
metrics.LateRMSE_m = sqrt(mean(positionSquared(late)));
metrics.RegulatorMean_ms = NaN;
metrics.RegulatorMax_ms = NaN;
if isfield(log,'controlTime')
    metrics.RegulatorMean_ms = 1000*mean(log.controlTime,'omitnan');
    metrics.RegulatorMax_ms = 1000*max(log.controlTime,[],'omitnan');
end

mask = log.imuEpoch & log.estimatorTime>c.period.imu*c.dt;
overruns = table(repmat(id,nnz(mask),1),log.time(mask)',1000*log.estimatorTime(mask)', ...
    'VariableNames',{'ID','Time_s','NavigationTime_ms'});
status.OverrunsCSV = root+"/overruns/"+id+".csv";
publish_csv(overruns,status.OverrunsCSV,session,shard);
if payload.captureTape
    status.TapeMAT = root+"/tapes/"+id+".mat";
    publish_mat(struct('tape',log.navTape),status.TapeMAT,session,shard);
end
status.TrajectorySHA256 = trajectory_digest(log);
end

function hash = trajectory_digest(log)
omit = {'runtime','estimatorTime','replayTime','bufferBytes','controlTime'};
names = setdiff(fieldnames(log),omit);
digest = java.security.MessageDigest.getInstance('SHA-256');
for k = 1:numel(names)
    values = log.(names{k});
    if ~(isnumeric(values) || islogical(values)), continue; end
    label = sprintf('%s:%s:%s;',names{k},class(values),sprintf('%d,',size(values)));
    digest.update(int8(label));
    if islogical(values)
        digest.update(int8(values(:)));
    else
        values(values==0) = 0;
        values(isnan(values)) = NaN;
        digest.update(typecast(values(:),'int8'));
    end
end
hash = lower(string(reshape(dec2hex(typecast(digest.digest(),'uint8'),2)',1,[])));
end

function publish_mat(payload,destination,session,shard)
temporary = tempname(session)+"_"+shard+".partial.mat";
save(temporary,'-struct','payload','-v7');
[ok,message] = movefile(temporary,destination,'f');
assert(ok,'AUV:HoldoutExport','Cannot publish %s: %s',destination,message);
end

function publish_csv(rows,destination,session,shard)
temporary = tempname(session)+"_"+shard+".partial.csv";
writetable(rows,temporary);
[ok,message] = movefile(temporary,destination,'f');
assert(ok,'AUV:HoldoutExport','Cannot publish %s: %s',destination,message);
end

function record(path,id,status,attempt)
[file,message] = fopen(path,'a');
assert(file~=-1,'AUV:HoldoutExport','Cannot write %s: %s',path,message);
cleanup = onCleanup(@() fclose(file)); %#ok<NASGU>
fprintf(file,'%s\t%s\t%s\t%s\n',timestamp(),id,status,attempt);
end

function value = timestamp()
value = string(datetime('now','TimeZone','UTC','Format',"yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"));
end
