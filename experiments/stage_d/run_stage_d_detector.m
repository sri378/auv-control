function run_stage_d_detector(shard,count)
arguments
    shard (1,1) double {mustBeInteger,mustBePositive} = 1
    count (1,1) double {mustBeInteger,mustBePositive} = 1
end
assert(shard<=count);
root = fullfile("results","stage_d");
out = fullfile(root,"detectors");
traces = fullfile(root,"detector_decisions");
if ~isfolder(out), mkdir(out); end
if ~isfolder(traces), mkdir(traces); end
[seed,profile,fault] = ndgrid(740101:740110,1:3,0:1);
profiles = ["Matched","Actuator","Combined"];
jobs = table(seed(:),reshape(profiles(profile),[],1),logical(fault(:)), ...
    'VariableNames',{'Seed','Profile','Fault'});
jobs.Arm = repmat("E",height(jobs),1);
jobs.Probe_N = 20*ones(height(jobs),1);
jobs.OfflineTruthControl = false(height(jobs),1);
for j=shard:count:height(jobs)
    key = jobs(j,:);
    id = compose("%d_%s_F%d",key.Seed,key.Profile,key.Fault);
    dest = fullfile(out,id+".csv");
    if isfile(dest), continue; end
    status = table(true,"",'VariableNames',{'Completed','Failure'});
    try
        [c,scenario,plant,mismatch,experiment] = stage_d_case(key);
        log = simulate_case(c,scenario,key.Seed,plant,false,mismatch,experiment);
        [science,original] = stage_d_metrics(log,c);
        params = struct('dt',c.dt,'imuStride',c.period.imu,'B',c.B, ...
            'thruster',c.thruster,'obs',c.obs);
        decisions = stage_d_shadow_detector(log.command,log.observerResidual(:,log.imuEpoch),params);
        assert(max(abs(decisions.Time_s-original.Time_s))<1e-10);
        [reference,candidate] = score_pair(science,decisions,scenario);
        writetable(original,fullfile(traces,id+"_frozen.csv"));
        writetable(decisions,fullfile(traces,id+"_nuisance.csv"));
        row = [repmat(key(:,1:3),2,1),repmat(status,2,1),struct2table([reference;candidate])];
    catch failure
        status.Completed = false;
        status.Failure = replace(string(getReport(failure,'basic','hyperlinks','off')),newline," ");
        row = [key(:,1:3),status];
        fprintf(2,'%s\n',getReport(failure,'extended','hyperlinks','off'));
    end
    tmp = dest+".partial";
    writetable(row,tmp,'FileType','text');
    movefile(tmp,dest);
    fprintf('%d/%d %s completed=%d\n',j,height(jobs),id,status.Completed);
end
end

function [a,b] = score_pair(a,decisions,scenario)
a.Detector = "Frozen";
b = a;
b.Detector = "Nuisance";
i = find(decisions.Latched>0,1);
b.FirstLatch_s = -1;
b.LatchIndex = 0;
if ~isempty(i)
    b.FirstLatch_s = decisions.Time_s(i);
    b.LatchIndex = decisions.Latched(i);
end
latched = ~isempty(i);
pre = latched && b.FirstLatch_s<scenario.faultTime;
b.HealthyAlarm = ~scenario.fault && latched;
b.PreOnsetLatch = scenario.fault && pre;
b.CorrectIsolation = scenario.fault && latched && ~pre && b.LatchIndex==scenario.faultIndex;
b.WrongIsolation = scenario.fault && latched && ~pre && ~b.CorrectIsolation;
b.MissedIsolation = scenario.fault && ~latched;
b.UnresolvedCandidate = ~latched && any(decisions.Candidate>0);
b.CorrectDelay_s = nan;
if b.CorrectIsolation, b.CorrectDelay_s = b.FirstLatch_s-scenario.faultTime; end
b.PreMeanGap = mean(decisions.Gap(decisions.Time_s<scenario.faultTime));
b.PreMeanScore = mean(decisions.Score(decisions.Time_s<scenario.faultTime));
b.PreMaxStreak = max(decisions.Streak(decisions.Time_s<scenario.faultTime));
t = decisions.Time_s>=scenario.faultTime+2;
scores = decisions{t,"Score"+(1:8)};
j = scenario.faultIndex;
b.PostTrueWinnerFraction = mean(decisions.Winner(t)==j);
b.PostMeanTrueRunnerUpGap = mean(scores(:,j)-max(scores(:,setdiff(1:8,j)),[],2));
% The experimental detector does not supply an effectiveness estimate.
b.FinalTrueThrusterHealth = nan;
b.FinalHealthBiasRMS = nan;
end
