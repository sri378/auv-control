function robustness_summary(out,jobs)
parts = cell(6,1);
for j = 1:6
    parts{j} = readtable(fullfile(out,"shard_"+j+"_runs.csv"),'TextType','string');
end
keys = {'Family','Severity','Condition','Seed','Version'};
runs = sortrows(vertcat(parts{:}),keys);
expected = sortrows(jobs,keys);
assert(isequal(runs(:,keys),expected(:,keys)) && height(runs)==384);
levels = {'HydroLevel','ActuatorLevel','CurrentLevel','SensorLevel'};
assert(isequal(runs{:,levels},expected{:,levels}));
runs.WrongIsolation = runs.Completed==1 & runs.FaultDetected==1 & runs.FaultIsolated==0;
runs.MissedDetection = runs.Completed==1 & runs.FaultInjected==1 & runs.FaultDetected==0 & runs.FalseAlarm==0;
runs.TrackingFlag = runs.Completed==1 & runs.FaultInjected==1 & runs.PositionPostOnsetRMSE_m>0.20;
runs.Failed = runs.Completed==0;
runs.CorrectIsolationDelay_s = runs.DetectionDelay_s;
runs.CorrectIsolationDelay_s(runs.FaultIsolated==0) = -1;
writetable(runs,fullfile(out,'runs.csv'));

metrics = ["PositionRMSE_m","PositionPostOnsetRMSE_m","MaximumDeviation_m","EstPositionRMSE_m", ...
    "EstAttitudeRMSE_deg","EstOutageRMSE_m","NEES","NEESPostOnset","NEES95_pct","NIS_IMU","NIS_DVL", ...
    "NIS_Depth","NIS_USBL","DetectionDelay_s","CorrectIsolationDelay_s","SquaredProducedThrust_N2s", ...
    "AbsoluteProducedThrust_Ns","CommandVariationRMS_Nps","CommandSignChanges2N","Saturated_pct", ...
    "AboveAllocationResidualThreshold_pct","ForceWrenchRMSE_N","MomentWrenchRMSE_Nm","FaultedThrusterHealthMAE", ...
    "FinalFaultedThrusterHealth","ObserverFullRank_pct","MeanMinSingular"];
[grp,families,severities,conditions,versions] = findgroups(runs.Family,runs.Severity,runs.Condition,runs.Version);
aggregate = cell(numel(families),1);
outcomes = cell(numel(families),1);
for j = 1:numel(families)
    t = runs(grp==j,:);
    key = table(families(j),severities(j),conditions(j),versions(j), ...
        'VariableNames',{'Family','Severity','Condition','Version'});
    aggregate{j} = summarize(t,metrics,key);
    outcomes{j} = count_outcomes(t,key);
end
writetable(vertcat(aggregate{:}),fullfile(out,'summary.csv'));
counts = vertcat(outcomes{:});
writetable(counts,fullfile(out,'fault_outcomes.csv'));

degradation = {};
for j = 1:height(counts)
    k = counts(j,:);
    if k.Family=="Matched", continue, end
    sample = runs(runs.Version==k.Version & runs.Condition==k.Condition & ...
        runs.Family==k.Family & runs.Severity==k.Severity,:);
    base = runs(runs.Version==k.Version & runs.Condition==k.Condition & runs.Family=="Matched",:);
    degradation{end+1} = compare(base,sample,metrics,k(:,{'Family','Severity','Condition','Version'})); %#ok<AGROW>
end
writetable(vertcat(degradation{:}),fullfile(out,'degradation_vs_matched.csv'));

paired = {};
groups = unique(runs(:,{'Family','Severity','Condition'}));
for j = 1:height(groups)
    k = groups(j,:);
    group = runs(runs.Family==k.Family & runs.Severity==k.Severity & runs.Condition==k.Condition,:);
    candidate = group(group.Version=="StageAGuarded",:);
    base = group(group.Version=="V1",:);
    paired{end+1} = compare(base,candidate,metrics,addvars(k,"StageAGuarded minus V1", ...
        'NewVariableNames','Comparison')); %#ok<AGROW>
    diagnostic = group(group.Version=="StageANominalWrench",:);
    if ~isempty(diagnostic)
        paired{end+1} = compare(diagnostic,candidate,metrics,addvars(k, ...
            "StageAGuarded minus nominal-wrench ablation",'NewVariableNames','Comparison')); %#ok<AGROW>
    end
end
writetable(vertcat(paired{:}),fullfile(out,'paired_summary.csv'));
end

function t = summarize(rows,metrics,key)
rows = rows(rows.Completed==1,:);
t = cell(numel(metrics),1);
for i = 1:numel(metrics)
    m = metrics(i);
    v = rows.(m);
    v = v(isfinite(v) & v>=0);
    t{i} = [key,describe(m,v)];
end
t = vertcat(t{:});
end

function row = count_outcomes(t,key)
ok = t.Completed==1;
fault = ok & t.FaultInjected==1;
n = sum(fault);
correct = sum(t.FaultIsolated(fault));
wrong = sum(t.WrongIsolation(fault));
miss = sum(t.MissedDetection(fault));
pre = sum(t.FalseAlarm(fault));
assert(correct+wrong+miss+pre==n);
limits = [NaN NaN];
if n>0
    z = sqrt(2)*erfinv(0.95);
    p = correct/n;
    delta = z*sqrt(p*(1-p)/n+z^2/(4*n^2));
    limits = max(0,min(1,(p+z^2/(2*n)+[-delta delta])/(1+z^2/n)));
end
row = [key,table(height(t),sum(ok),sum(~ok),sum(t.FaultInjected),n,correct,wrong,miss,pre, ...
    sum(t.FalseAlarm(ok & ~fault)),sum(t.TrackingFlag),correct/n,limits(1),limits(2), ...
    'VariableNames',{'Scheduled','Completed','Failed','FaultsScheduled','FaultTrials','Correct','Wrong','Missed', ...
    'PreOnsetFalseAlarm','HealthyFalseAlarm','TrackingFlag','CorrectRate','Wilson95Low','Wilson95High'})];
end

function t = compare(base,candidate,metrics,key)
[~,i,j] = intersect(base.Seed,candidate.Seed);
ok = base.Completed(i)==1 & candidate.Completed(j)==1;
t = cell(numel(metrics),1);
for k = 1:numel(metrics)
    m = metrics(k);
    a = base.(m)(i);
    b = candidate.(m)(j);
    valid = ok & isfinite(a) & isfinite(b) & a>=0 & b>=0;
    t{k} = [key,describe(m,b(valid)-a(valid))];
end
t = vertcat(t{:});
end

function t = describe(metric,v)
n = numel(v);
s = NaN(1,7);
if n>0
    stream = RandStream('mt19937ar','Seed',76420);
    bootstrap = sort(mean(v(randi(stream,n,n,4000)),1));
    s = [mean(v),std(v),median(v),min(v),max(v),bootstrap(100),bootstrap(3900)];
end
t = [table(metric,n,'VariableNames',{'Metric','Valid'}),array2table(s, ...
    'VariableNames',{'Mean','SD','Median','Min','Max','CI95Low','CI95High'})];
end
