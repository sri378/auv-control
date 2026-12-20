function summarize_performance(out)
phases = ["navigation","gains","integration","ablation","benchmark","final"];
for phase = phases
    path = fullfile(out,phase+"_runs.csv");
    shards = strings(4,1);
    for k = 1:4
        shards(k) = fullfile(out,phase+"_"+k+"_runs.csv");
    end
    if all(isfile(shards))
        parts = cellfun(@read_runs,cellstr(shards),'UniformOutput',false);
        rows = vertcat(parts{:});
        rows = sortrows(rows,{'Version','Condition','Seed','Oracle'});
        writetable(rows,path);
    elseif isfile(path)
        rows = read_runs(path);
    else
        continue
    end
    keys = {'Version','Condition','Seed','Oracle'};
    assert(height(unique(rows(:,keys)))==height(rows),'Duplicate experiment key.');
    metrics = ["PositionPostOnsetRMSE_m","PositionRMSE_m","AttitudeRMSE_deg", ...
        "EstPositionRMSE_m","EstAttitudeRMSE_deg","NEES","NEES95_pct","Position3Sigma_pct", ...
        "NIS_IMU","NIS_DVL","NIS_Depth","NIS_USBL","NIS95_pct_IMU","NIS95_pct_DVL", ...
        "NIS95_pct_Depth","NIS95_pct_USBL","DetectionDelay_s","FaultedThrusterHealthMAE", ...
        "FinalFaultedThrusterHealth","SquaredProducedThrust_N2s","CommandVariation_N", ...
        "CommandVariationRMS_Nps","CommandReversals2N","ForceWrenchRMSE_N", ...
        "MomentWrenchRMSE_Nm","AboveAllocationResidualThreshold_pct","ObserverFullRank_pct"];
    additions = ["CommandSignChanges2N","NEESPostOnset","NEES_at_20s","NEES_at_25s","NEES_at_35s"];
    metrics = [metrics,additions(ismember(additions,string(rows.Properties.VariableNames)))];
    summarize_groups(rows,metrics,out,phase);
    pairs = make_pairs(rows);
    if ~isempty(pairs)
        writetable(pairs,fullfile(out,phase+"_paired.csv"));
        summarize_pairs(pairs,out,phase);
    end
    if phase=="final"
        assert(numel(unique(rows.Seed))==30 && height(rows)==360,'Unexpected final evaluation coverage.');
        plot_performance(rows,pairs,out);
    end
end
end

function t = read_runs(path)
t = readtable(path,'TextType','string','Delimiter',',');
end

function summarize_groups(rows,metrics,out,phase)
[groups,v,condition,oracle] = findgroups(rows.Version,rows.Condition,rows.Oracle);
rec = cell(numel(v)*numel(metrics),1);
detection = cell(numel(v),1);
for j = 1:numel(v)
    t = rows(groups==j,:);
    for k = 1:numel(metrics)
        f = metrics(k);
        keep = t.Completed==1 & t.(f)>=0;
        vals = t.(f)(keep);
        s = spread(vals);
        rec{(j-1)*numel(metrics)+k} = table(v(j),condition(j),oracle(j),f,height(t),numel(vals), ...
            s(1),s(2),s(3),s(4),s(5),s(6),s(7),'VariableNames', ...
            {'Version','Condition','Oracle','Metric','Scheduled','Valid','Mean','SD','Median','Min','Max','CI95Low','CI95High'});
    end
    detection{j} = table(v(j),condition(j),oracle(j),height(t),sum(t.Completed), ...
        sum(t.FaultInjected),sum(t.FaultDetected),sum(t.FaultIsolated),sum(t.FalseAlarm), ...
        'VariableNames',{'Version','Condition','Oracle','Scheduled','Completed','Faults','Detected','Isolated','FalseAlarms'});
end
writetable(vertcat(rec{:}),fullfile(out,phase+"_summary.csv"));
writetable(vertcat(detection{:}),fullfile(out,phase+"_detection.csv"));
end

function pairs = make_pairs(rows)
rows = rows(rows.Oracle==0,:);
parts = {};
for version = unique(rows.Version)'
    d = rows(rows.Version==version & rows.Condition=="D",:);
    e = rows(rows.Version==version & rows.Condition=="E",:);
    parts{end+1} = align(d,e,version+" D",version+" E","Combined","Within version"); %#ok<AGROW>
end
for condition = unique(rows.Condition)'
    base = rows(rows.Version=="V0" & rows.Condition==condition,:);
    final = rows(rows.Version=="V6" & rows.Condition==condition,:);
    parts{end+1} = align(base,final,"V0","V6",condition,"Between versions"); %#ok<AGROW>
end
d = rows(rows.Version=="V0" & rows.Condition=="D",:);
e = rows(rows.Version=="V6" & rows.Condition=="E",:);
parts{end+1} = align(d,e,"V0 D","V6 E","Combined","System vs audited standard");
pairs = vertcat(parts{:});
end

function pairs = align(a,b,first,second,condition,comparison)
[seed,j,k] = intersect(a.Seed,b.Seed);
valid = a.Completed(j)==1 & b.Completed(k)==1;
original = a.PositionPostOnsetRMSE_m(j);
new = b.PositionPostOnsetRMSE_m(k);
reduction = original-new;
percent = 100*reduction./max(original,eps);
effort = b.SquaredProducedThrust_N2s(k)./max(a.SquaredProducedThrust_N2s(j),eps)-1;
effort(~valid) = -1;
reduction(~valid) = -1;
percent(~valid) = -1;
pairs = table(repmat(comparison,size(seed)),repmat(condition,size(seed)),repmat(first,size(seed)), ...
    repmat(second,size(seed)),seed,valid,original,new,reduction,percent,100*effort,valid & reduction>0, ...
    'VariableNames',{'Comparison','Condition','Reference','Candidate','Seed','Valid', ...
    'ReferenceRMSE_m','CandidateRMSE_m','Reduction_m','Reduction_pct','EffortChange_pct','Improved'});
end

function summarize_pairs(pairs,out,phase)
[groups,type,cond,ref,cand] = findgroups(pairs.Comparison,pairs.Condition,pairs.Reference,pairs.Candidate);
rec = cell(numel(type),1);
for j = 1:numel(type)
    p = pairs(groups==j,:);
    valid = p.Valid;
    s = spread(p.Reduction_m(valid));
    f = spread(p.Reduction_pct(valid));
    rec{j} = table(type(j),cond(j),ref(j),cand(j),height(p),sum(valid),sum(p.Improved), ...
        s(1),s(2),s(3),s(4),s(5),s(6),s(7),f(1),f(6),f(7),mean(p.EffortChange_pct(valid)), ...
        'VariableNames',{'Comparison','Condition','Reference','Candidate','Scheduled','Valid','Improved', ...
        'Mean_m','SD_m','Median_m','Min_m','Max_m','Low95_m','High95_m','Mean_pct','Low95_pct','High95_pct','MeanEffortChange_pct'});
end
writetable(vertcat(rec{:}),fullfile(out,phase+"_paired_summary.csv"));
end

function s = spread(values)
if isempty(values)
    s = NaN(1,7);
    return
end
values = values(:);
n = numel(values);
stream = RandStream('mt19937ar','Seed',15832);
resample = sort(mean(values(randi(stream,n,n,3000)),1));
s = [mean(values),std(values),median(values),min(values),max(values),resample(75),resample(2925)];
end
