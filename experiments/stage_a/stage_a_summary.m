function stage_a_summary(out,batch)
parts = cell(4,1);
for j = 1:4
    parts{j} = readtable(fullfile(out,"dev_"+j+"_runs.csv"),'TextType','string');
end
runs = sortrows(vertcat(parts{:}),{'Seed','Condition','Version'});
versions = ["V6","StageA"];
expectedSeeds = (8301:8330)';
if batch=="guard"
    versions = [versions,"StageAGuarded"];
    expectedSeeds = (8361:8390)';
end
assert(height(runs)==90*numel(versions) && isequal(unique(runs.Seed),expectedSeeds));
assert(height(unique(runs(:,{'Seed','Condition','Version'})))==height(runs));
a = runs(runs.Version=="V6",:);
for version = versions(2:end)
    b = runs(runs.Version==version,:);
    assert(isequal(a.Seed,b.Seed) && isequal(a.Condition,b.Condition));
end
runs.WrongIsolation = runs.Completed==1 & runs.FaultDetected==1 & runs.FaultIsolated==0;
runs.MissedDetection = runs.Completed==1 & runs.FaultInjected==1 & runs.FaultDetected==0 & runs.FalseAlarm==0;
runs.Failed = runs.Completed==0;
runs.CorrectIsolationDelay_s = runs.DetectionDelay_s;
runs.CorrectIsolationDelay_s(runs.FaultIsolated==0) = -1;
writetable(runs,fullfile(out,'development_runs.csv'));
metrics = ["PositionPostOnsetRMSE_m","PositionRMSE_m","EstPositionRMSE_m","EstAttitudeRMSE_deg", ...
    "NEES","NEESPostOnset","NEES95_pct","NIS_IMU","NIS_DVL","NIS_Depth","NIS_USBL", ...
    "DetectionDelay_s","CorrectIsolationDelay_s","SquaredProducedThrust_N2s", ...
    "CommandVariationRMS_Nps","CommandSignChanges2N","MaximumDeviation_m"];
groups = ["A","E","T3","T2Light","AllFaults"];
summary = {};
detection = {};
paired = {};
for condition = groups
    keep = runs.Condition==condition | (condition=="AllFaults" & runs.FaultInjected==1);
    rows = runs(keep,:);
    for version = versions
        arm = rows(rows.Version==version,:);
        for metric = metrics
            valid = arm.Completed==1 & arm.(metric)>=0;
            summary{end+1} = describe(version,condition,metric,arm.(metric)(valid),arm.Seed(valid)); %#ok<AGROW>
        end
        for event = ["FaultIsolated","WrongIsolation","MissedDetection","FalseAlarm","Failed"]
            scope = arm.Completed==1;
            if event=="Failed"
                scope = true(height(arm),1);
            elseif event~="FalseAlarm"
                scope = scope & arm.FaultInjected==1;
            end
            affected = scope & arm.(event)==1;
            n = sum(scope);
            k = sum(affected);
            interval = [NaN,NaN];
            seedInterval = interval;
            if n>0 && condition~="AllFaults"
                interval = wilson(k,n);
            elseif n>0
                [~,~,idx] = unique(arm.Seed(scope));
                seedEvent = accumarray(idx,double(affected(scope)),[],@max);
                seedInterval = wilson(sum(seedEvent),numel(seedEvent));
            end
            detection{end+1} = table(version,condition,event,height(arm),n,k,k/n, ...
                interval(1),interval(2),seedInterval(1),seedInterval(2),'VariableNames', ...
                {'Version','Condition','Event','Scheduled','Trials','Count','Rate', ...
                'Wilson95Low','Wilson95High','AnyEventPerSeed95Low','AnyEventPerSeed95High'}); %#ok<AGROW>
        end
    end
    for pair = nchoosek(1:numel(versions),2)'
        a = rows(rows.Version==versions(pair(1)),:);
        b = rows(rows.Version==versions(pair(2)),:);
        for metric = [metrics,"FaultIsolated","WrongIsolation","MissedDetection","FalseAlarm"]
            valid = a.Completed==1 & b.Completed==1 & a.(metric)>=0 & b.(metric)>=0;
            if startsWith(metric,"Fault") || ismember(metric,["WrongIsolation","MissedDetection"])
                valid = valid & a.FaultInjected==1;
            end
            delta = double(b.(metric)(valid))-double(a.(metric)(valid));
            paired{end+1} = describe(versions(pair(2))+" minus "+versions(pair(1)), ...
                condition,metric,delta,a.Seed(valid)); %#ok<AGROW>
        end
    end
end
writetable(vertcat(summary{:}),fullfile(out,'development_summary.csv'));
writetable(vertcat(detection{:}),fullfile(out,'detection_summary.csv'));
writetable(vertcat(paired{:}),fullfile(out,'paired_summary.csv'));
end

function row = describe(version,condition,metric,values,seeds)
values = double(values(:));
count = numel(values);
result = NaN(1,9);
if count>0
    v = sort(values);
    % Cluster by seed so repeated stress conditions are not independent.
    [~,~,idx] = unique(seeds);
    sums = accumarray(idx,values);
    counts = accumarray(idx,ones(size(values)));
    stream = RandStream('mt19937ar','Seed',17612);
    pick = randi(stream,numel(sums),numel(sums),4000);
    boot = sort(sum(sums(pick),1)./sum(counts(pick),1));
    result = [mean(values),std(values),median(values),min(values),max(values), ...
        v(max(1,ceil(0.1*count))),v(ceil(0.9*count)),boot(100),boot(3900)];
end
row = [table(version,condition,metric,count,numel(unique(seeds)), ...
    'VariableNames',{'Version','Condition','Metric','Rows','Seeds'}), ...
    array2table(result,'VariableNames',{'Mean','SD','Median','Min','Max','P10','P90','CI95Low','CI95High'})];
end

function interval = wilson(k,n)
z = sqrt(2)*erfinv(0.95);
p = k/n;
centre = (p+z^2/(2*n))/(1+z^2/n);
width = z*sqrt(p*(1-p)/n+z^2/(4*n^2))/(1+z^2/n);
interval = [max(0,centre-width),min(1,centre+width)];
end
