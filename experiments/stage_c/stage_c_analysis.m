function stage_c_analysis(root,makeFigures)
% Reconcile the Stage C manifests before calculating seed-paired estimates.
arguments
    root (1,1) string = fullfile("results","stage_c")
    makeFigures (1,1) logical = true
end

phases = ["development","confirmation"];
events = ["HealthyAlarm","PreOnsetLatch","CorrectIsolation","WrongIsolation", ...
    "MissedIsolation","UnresolvedCandidate"];
required = ["PositionRMSE_m","PositionPostOnsetRMSE_m","MaximumDeviation_m", ...
    "PositionErrorRMS","VelocityErrorRMS","AttitudeErrorRMS","NormalizedNEES", ...
    "PositionNEES","VelocityNEES","AttitudeNEES","CorrectDelay_s", ...
    "SquaredProducedThrust_N2s","CommandVariationRMS_Nps","P99Time_ms", ...
    "MaxTime_ms","DeadlineMisses","PeakBufferBytes",events];
[runs,metrics] = read_runs(root,phases,required);
[runs,overruns] = read_overruns(root,runs,phases);
runs.Faulted = ~ismember(runs.Profile,["Healthy","HealthyActuator","Outage"]);
validate_events(runs,events);
runs.NormalizedNEESDistanceFromOne = abs(runs.NormalizedNEES-1);
metrics(end+1) = "NormalizedNEESDistanceFromOne";
for quantity = ["Position","Velocity","Attitude"]
    metric = quantity+"NEESDistanceFromOne";
    runs.(metric) = abs(runs.(quantity+"NEES")/3-1);
    metrics(end+1) = metric; %#ok<AGROW>
end
runs.P99BelowDeadline = runs.Completed & runs.P99Time_ms<10;
runs.NoDeadlineMisses = runs.Completed & runs.DeadlineMisses==0;
runs.WithinHistoryBudget = runs.Completed & runs.PeakBufferBytes<=2^21;

stream = RandStream('mt19937ar','Seed',203091327);
[arms,outcomes,timing,worst] = arm_summaries(runs,metrics,events,stream);
[pairs,paired] = pair_summaries(runs,metrics,events,stream);
[matched,criteria] = matched_criteria(pairs,stream);

writetable(runs,fullfile(root,"runs.csv"));
writetable(runs(~runs.Completed,:),fullfile(root,"failed_runs.csv"));
writetable(arms,fullfile(root,"arm_summary.csv"));
writetable(outcomes,fullfile(root,"fault_outcomes.csv"));
writetable(pairs,fullfile(root,"paired_runs.csv"));
writetable(paired,fullfile(root,"paired_summary.csv"));
writetable(pairs(~pairs.CompletePair,pair_metadata()),fullfile(root,"incomplete_pairs.csv"));
writetable(matched,fullfile(root,"matched_pairs.csv"));
writetable(criteria,fullfile(root,"matched_criteria.csv"));
writetable(timing,fullfile(root,"timing_summary.csv"));
writetable(overruns,fullfile(root,"deadline_overruns.csv"));
writetable(runs(runs.ObservedOverruns>0,{'Phase','Profile','Arm','Seed','Completed','RawRunCSV', ...
    'RawOverrunCSV','P99Time_ms','MaxTime_ms','ObservedOverruns'}),fullfile(root,"overrun_runs.csv"));
writetable(worst,fullfile(root,"worst_cases.csv"));

if makeFigures
    folder = fullfile("figures","stage_c");
    if ~isfolder(folder), mkdir(folder); end
    plot_contrasts(paired,phases,["D-C","E-D"], ...
        ["PositionErrorRMS","VelocityErrorRMS","AttitudeErrorRMS","NormalizedNEESDistanceFromOne"], ...
        ["Position RMSE (m)","Velocity RMSE (m/s)","Attitude RMSE (rad)","|Normalized NEES − 1|"], ...
        ones(1,4),folder,"navigation_contrasts");
    plot_contrasts(paired,phases,["E-A","E-B"], ...
        ["PositionPostOnsetRMSE_m","SquaredProducedThrust_N2s","CommandVariationRMS_Nps"], ...
        ["15–40 s position RMSE (m)","Squared produced thrust (10^{4} N^{2} s)","RMS command rate (N/s)"], ...
        [1,1e4,1],folder,"system_contrasts");
    plot_events(outcomes,phases,folder);
    plot_criteria(criteria,phases,folder);
end
end

function [runs,metrics] = read_runs(root,phases,required)
base = ["Seed","Profile","Arm","Completed","Failure"];
blocks = cell(numel(phases),1);
for p = 1:numel(phases)
    phase = phases(p);
    jobs = stage_c_jobs(phase);
    files = compose("%06d_%s_%s.csv",jobs.Seed,jobs.Profile,jobs.Arm);
    assert(numel(unique(files))==height(jobs),'Stage C %s manifest contains duplicates.',phase);
    listing = dir(fullfile(root,phase,"*.csv"));
    seen = string({listing.name});
    missingFiles = setdiff(files,seen);
    extraFiles = setdiff(seen,files);
    assert(isempty(missingFiles) && isempty(extraFiles), ...
        'Stage C %s manifest mismatch. Missing (%d): %s. Unexpected (%d): %s.', ...
        phase,numel(missingFiles),strjoin(missingFiles(1:min(5,end)),', '), ...
        numel(extraFiles),strjoin(extraFiles(1:min(5,end)),', '));
    jobs.Phase = repmat(phase,height(jobs),1);
    jobs.RawRunCSV = fullfile(phase,files);
    blocks{p} = jobs;
end
runs = movevars(vertcat(blocks{:}),"Phase","Before","Seed");
runs.Completed = false(height(runs),1);
runs.Failure = strings(height(runs),1);
records = cell(height(runs),1);
phaseMetrics = repmat({strings(1,0)},numel(phases),1);
for p = 1:numel(phases)
    for j = reshape(find(runs.Phase==phases(p)),1,[])
        filename = fullfile(root,runs.RawRunCSV(j));
        record = readtable(filename,'TextType','string');
        names = string(record.Properties.VariableNames);
        assert(height(record)==1 && all(ismember(base,names)), ...
            'Stage C record must contain one row and the required metadata: %s.',filename);
        assert(isequal(record.Seed,runs.Seed(j)) && isequal(string(record.Profile),runs.Profile(j)) && ...
            isequal(string(record.Arm),runs.Arm(j)), ...
            'Stage C record key does not match its manifest filename: %s.',filename);
        status = lower(string(record.Completed));
        assert(ismember(status,["0","1","true","false"]),'Invalid completion status: %s.',filename);
        runs.Completed(j) = ismember(status,["1","true"]);
        failure = "";
        if ~ismissing(record.Failure), failure = string(record.Failure); end
        assert(runs.Completed(j)==(strlength(failure)==0),'Conflicting completion and failure fields: %s.',filename);
        runs.Failure(j) = failure;
        if ~runs.Completed(j), continue; end
        columns = setdiff(names,base,'stable');
        assert(all(ismember(required,columns)),'Incomplete Stage C metric schema: %s.',filename);
        if isempty(phaseMetrics{p}), phaseMetrics{p} = columns; end
        assert(isempty(setxor(columns,phaseMetrics{p})),'Inconsistent Stage C metric schema within phase: %s.',filename);
        records{j} = numeric_metrics(record,phaseMetrics{p},filename);
    end
end
metrics = unique([phaseMetrics{:},required],'stable');
values = nan(height(runs),numel(metrics));
for p = 1:numel(phases)
    completed = runs.Completed & runs.Phase==phases(p);
    [~,columns] = ismember(phaseMetrics{p},metrics);
    if any(completed), values(completed,columns) = vertcat(records{completed}); end
end
runs = [runs,array2table(values,'VariableNames',metrics)];
end

function values = numeric_metrics(record,metrics,filename)
values = nan(1,numel(metrics));
for k = 1:numel(metrics)
    value = record.(metrics(k));
    if isnumeric(value) || islogical(value)
        values(k) = double(value);
    else
        token = lower(string(value));
        if ismember(token,["true","false"])
            values(k) = double(token=="true");
        elseif ~ismissing(token) && ~ismember(token,["","nan"])
            values(k) = str2double(token);
            assert(~isnan(values(k)),'Invalid value for %s: %s.',metrics(k),filename);
        end
    end
end
end

function [runs,overruns] = read_overruns(root,runs,phases)
runs.RawOverrunCSV = strings(height(runs),1);
runs.ObservedOverruns = zeros(height(runs),1);
key = {'Phase','Profile','Arm','Seed','Completed','RawRunCSV','RawOverrunCSV'};
columns = {'Epoch_s','Estimator_ms','Replay_ms'};
records = cell(height(runs)+1,1);
records{end} = [runs([],key),array2table(zeros(0,3),'VariableNames',columns)];
for phase = phases
    listing = dir(fullfile(root,phase,"overruns","*.csv"));
    seen = string({listing.name});
    ix = find(runs.Phase==phase);
    names = extractAfter(runs.RawRunCSV(ix),phase+filesep);
    [recognized,jobs] = ismember(seen,names);
    assert(all(recognized),'Unexpected Stage C timing sidecar in phase %s: %s.',phase,strjoin(seen(~recognized),', '));
    for k = 1:numel(seen)
        j = ix(jobs(k));
        path = fullfile(phase,"overruns",seen(k));
        times = readtable(fullfile(root,path));
        assert(height(times)>0 && isequal(times.Properties.VariableNames,columns), ...
            'Invalid Stage C timing sidecar: %s.',path);
        assert(all(isfinite(times{:,:}),'all') && all(diff(times.Epoch_s)>0) && ...
            all(times.Estimator_ms>10 & times.Replay_ms>=0), ...
            'Invalid Stage C overrun epoch or duration: %s.',path);
        runs.ObservedOverruns(j) = height(times);
        runs.RawOverrunCSV(j) = path;
        if runs.Completed(j)
            assert(abs(max(times.Estimator_ms)-runs.MaxTime_ms(j))<=1e-9, ...
                'Stage C timing maxima disagree with the run record: %s.',path);
        end
        records{j} = [key_counts(runs(j,key),height(times)),times];
    end
end
wrong = runs.Completed & runs.ObservedOverruns~=runs.DeadlineMisses;
assert(~any(wrong),'Stage C overrun counts disagree with the run records: %s.', ...
    strjoin(runs.RawRunCSV(wrong),', '));
overruns = vertcat(records{~cellfun('isempty',records)});
end

function validate_events(runs,events)
done = runs.Completed;
flags = runs{done,events};
assert(all(ismember(flags,[0,1]),'all'),'Completed Stage C runs require binary event outcomes.');
faulted = done & runs.Faulted;
healthy = done & ~runs.Faulted;
assert(all(sum(runs{faulted,events(2:5)},2)==1) && ...
    all(runs{healthy,events(2:5)}==0,'all') && all(runs.HealthyAlarm(faulted)==0), ...
    'Fault outcome categories disagree with the manifest trial types.');
assert(all(isfinite(runs.CorrectDelay_s(done))==(runs.CorrectIsolation(done)==1)), ...
    'A correct-isolation delay requires a correct first latch.');
end

function [arms,outcomes,timing,worst] = arm_summaries(runs,metrics,events,stream)
groups = unique(runs(:,{'Phase','Profile','Arm'}),'rows','stable');
arms = cell(height(groups),1);
outcomes = cell(height(groups),1);
timing = cell(height(groups),1);
worst = cell(height(groups),1);
worstMetrics = ["PositionPostOnsetRMSE_m","MaximumDeviation_m","PositionErrorRMS", ...
    "NormalizedNEESDistanceFromOne","CorrectDelay_s","SquaredProducedThrust_N2s", ...
    "CommandVariationRMS_Nps","P99Time_ms","MaxTime_ms","DeadlineMisses","PeakBufferBytes"];
for j = 1:height(groups)
    key = groups(j,:);
    block = runs(runs.Phase==key.Phase & runs.Profile==key.Profile & runs.Arm==key.Arm,:);
    done = block(block.Completed,:);
    counts = table(height(block),height(done),height(block)-height(done), ...
        'VariableNames',{'Scheduled','Completed','Failed'});
    arms{j} = [key_counts([key,counts],numel(metrics)),describe(metrics,done{:,metrics},stream)];
    applicable = profile_events(events,block.Faulted(1));
    kinds = [applicable,"RunFailure"]';
    trials = [repmat(height(done),numel(applicable),1);height(block)];
    occurred = [sum(done{:,applicable},1)';counts.Failed];
    [proportion,low,high] = wilson(occurred,trials);
    outcomes{j} = [key_counts([key,counts],numel(kinds)), ...
        table(kinds,occurred,trials,proportion,low,high, ...
        'VariableNames',{'Event','Count','Trials','Proportion','Wilson95Low','Wilson95High'})];
    timing{j} = [key,counts,table(sum(done.P99BelowDeadline),sum(done.DeadlineMisses>0), ...
        sum(done.DeadlineMisses,'omitnan'),max_or_nan(done.P99Time_ms),max_or_nan(done.MaxTime_ms), ...
        max_or_nan(done.PeakBufferBytes),sum(done.WithinHistoryBudget), ...
        counts.Failed==0 && all(done.P99BelowDeadline), ...
        counts.Failed==0 && all(done.NoDeadlineMisses), ...
        counts.Failed==0 && all(done.WithinHistoryBudget), ...
        'VariableNames',{'RunsP99Below10ms','RunsWithOverruns','TotalOverruns','WorstP99_ms','MaxTime_ms', ...
        'PeakBufferBytes','RunsWithin2MiB','AllRunsP99Below10ms','ZeroOverrunsAllRuns','AllRunsWithin2MiB'})];
    cases = cell(numel(worstMetrics),1);
    for k = 1:numel(worstMetrics)
        metric = worstMetrics(k);
        v = done.(metric);
        value = max_or_nan(v);
        tied = find(v==value);
        chosen = done(tied(1:min(1,end)),{'Seed','RawRunCSV'});
        cases{k} = [key_counts(key,height(chosen)),chosen, ...
            key_counts(table(metric,value,numel(tied),'VariableNames',{'Metric','Value','TiedRuns'}),height(chosen))];
    end
    worst{j} = vertcat(cases{:});
end
arms = vertcat(arms{:});
outcomes = vertcat(outcomes{:});
timing = vertcat(timing{:});
worst = vertcat(worst{:});
end

function [pairs,summary] = pair_summaries(runs,metrics,events,stream)
groups = unique(runs(:,{'Phase','Profile'}),'rows','stable');
baseArms = ["C","D","A","B"];
candidateArms = ["D","E","E","E"];
pairRows = cell(height(groups),numel(baseArms));
stats = cell(size(pairRows));
for j = 1:height(groups)
    key = groups(j,:);
    block = runs(runs.Phase==key.Phase & runs.Profile==key.Profile,:);
    applicable = profile_events(events,block.Faulted(1));
    inapplicable = setdiff(events,applicable);
    for k = 1:numel(baseArms)
        a = sortrows(block(block.Arm==baseArms(k),:),'Seed');
        b = sortrows(block(block.Arm==candidateArms(k),:),'Seed');
        assert(isequal(a.Seed,b.Seed),'Stage C manifest arms have different paired seeds.');
        contrast = candidateArms(k)+"-"+baseArms(k);
        pairKey = [key,table(contrast,'VariableNames',{'Contrast'})];
        ok = a.Completed & b.Completed;
        data = b{:,metrics}-a{:,metrics};
        data(:,ismember(metrics,inapplicable)) = NaN;
        metadata = table(a.Seed,a.RawRunCSV,b.RawRunCSV,a.Completed,b.Completed,a.Failure,b.Failure,ok, ...
            'VariableNames',{'Seed','BaselineCSV','CandidateCSV','BaselineCompleted','CandidateCompleted', ...
            'BaselineFailure','CandidateFailure','CompletePair'});
        ratioMetrics = ["SquaredProducedThrust_N2s","CommandVariationRMS_Nps"];
        baseline = a{:,ratioMetrics};
        ratios = b{:,ratioMetrics}./baseline;
        ratios(baseline<=0 | ~isfinite(ratios)) = NaN;
        pairRows{j,k} = [key_counts(pairKey,height(a)),metadata, ...
            array2table(data,'VariableNames',metrics), ...
            array2table(ratios,'VariableNames',ratioMetrics+"Ratio")];
        counts = table(height(a),sum(ok),sum(~ok), ...
            'VariableNames',{'ScheduledPairs','CompletePairs','IncompletePairs'});
        keep = ~ismember(metrics,inapplicable);
        stats{j,k} = [key_counts([pairKey,counts],sum(keep)),describe(metrics(keep),data(:,keep),stream)];
    end
end
pairs = vertcat(pairRows{:});
summary = vertcat(stats{:});
end

function [matched,criteria] = matched_criteria(pairs,stream)
metrics = ["PositionPostOnsetRMSE_m","SquaredProducedThrust_N2sRatio","CommandVariationRMS_NpsRatio"];
thresholds = [0.03;1.20;1.20];
matched = pairs(pairs.Profile=="Matched" & pairs.Contrast=="E-B",[pair_metadata(),metrics]);
phases = unique(matched.Phase,'stable');
parts = cell(numel(phases),1);
for j = 1:numel(phases)
    block = matched(matched.Phase==phases(j),:);
    stats = describe(metrics,block{:,metrics},stream);
    pass = stats.Valid==height(block) & stats.CI95High<=thresholds;
    parts{j} = [table(repmat(phases(j),numel(metrics),1),repmat(height(block),numel(metrics),1), ...
        repmat(sum(block.CompletePair),numel(metrics),1),'VariableNames',{'Phase','ScheduledPairs','CompletePairs'}), ...
        stats,table(thresholds,pass,'VariableNames',{'UpperLimit','Pass'})];
end
criteria = vertcat(parts{:});
end

function names = pair_metadata()
names = ["Phase","Profile","Contrast","Seed","BaselineCSV","CandidateCSV", ...
    "BaselineCompleted","CandidateCompleted","BaselineFailure","CandidateFailure","CompletePair"];
end

function names = profile_events(events,faulted)
if faulted, names = events(2:end); else, names = events([1,end]); end
end

function rows = key_counts(row,n)
rows = row(ones(n,1),:);
end

function out = describe(metrics,values,stream)
stats = nan(numel(metrics),7);
n = sum(isfinite(values),1)';
for k = 1:numel(metrics)
    sample = values(isfinite(values(:,k)),k);
    if isempty(sample), continue; end
    if n(k)==1
        bounds = [sample sample];
    else
        indices = randi(stream,n(k),n(k),10000);
        resampled = sort(mean(sample(indices),1));
        bounds = resampled([250,9750]);
    end
    stats(k,:) = [mean(sample),std(sample),median(sample),min(sample),max(sample),bounds];
end
out = [table(metrics(:),n,'VariableNames',{'Metric','Valid'}),array2table(stats, ...
    'VariableNames',{'Mean','SD','Median','Min','Max','CI95Low','CI95High'})];
end

function [p,low,high] = wilson(success,n)
p = success./n;
z = sqrt(2)*erfinv(.95);
center = (p+z^2./(2*n))./(1+z^2./n);
half = z*sqrt(p.*(1-p)./n+z^2./(4*n.^2))./(1+z^2./n);
low = max(0,center-half);
high = min(1,center+half);
low(n==0) = NaN;
high(n==0) = NaN;
end

function value = max_or_nan(x)
x = x(isfinite(x));
if isempty(x), value = NaN; else, value = max(x); end
end

function plot_contrasts(stats,phases,contrasts,metrics,labels,scales,folder,filename)
[f,tiles,guard] = canvas(numel(metrics),2,1120,225*numel(metrics)+110); %#ok<ASGLU>
title(tiles,'Mean paired changes with bootstrap 95% intervals');
colors = [0 .45 .70;.84 .37 0];
markers = ["o","d"];
for j = 1:numel(metrics)
    selected = stats(stats.Metric==metrics(j) & ismember(stats.Contrast,contrasts),:);
    units = scales(j);
    extent = padded_limits([0;selected.CI95Low;selected.CI95High;selected.Mean]/units);
    for k = 1:numel(phases)
        ax = nexttile(tiles);
        block = selected(selected.Phase==phases(k),:);
        profiles = unique(block.Profile,'stable');
        profile_axis(ax,profiles);
        xline(ax,0,':','Color',[.36 .36 .36],'HandleVisibility','off');
        for c = 1:numel(contrasts)
            rows = block(block.Contrast==contrasts(c),:);
            [~,index] = ismember(rows.Profile,profiles);
            intervals(ax,rows.Mean/units,rows.CI95Low/units,rows.CI95High/units, ...
                index+(2*c-3)*.18,colors(c,:),markers(c),contrasts(c));
        end
        xlim(ax,extent);
        if j==1, title(ax,capitalize(phases(k))); end
        xlabel(ax,labels(j));
        if j==1 && k==1
            key = legend(ax,'Orientation','horizontal');
            key.Layout.Tile = 'south';
        end
    end
end
save_figure(f,folder,filename);
end

function plot_events(outcomes,phases,folder)
[f,tiles,guard] = canvas(1,3,1320,515); %#ok<ASGLU>
colors = [0 .45 .70;.84 .37 0;0 .62 .45;.80 .47 .65;.35 .35 .35];
markers = ["o","d","s","^","v"];
for j = 1:3
    phase = phases(1+(j==3));
    event = "CorrectIsolation";
    if j==1, event = "HealthyAlarm"; end
    block = outcomes(outcomes.Phase==phase & outcomes.Event==event,:);
    ax = nexttile(tiles);
    profiles = unique(block.Profile,'stable');
    profile_axis(ax,profiles);
    for k = 1:5
        label = string(char('A'+k-1));
        rows = block(block.Arm==label,:);
        [~,index] = ismember(rows.Profile,profiles);
        intervals(ax,rows.Proportion,rows.Wilson95Low,rows.Wilson95High, ...
            index+(k-3)*.13,colors(k,:),markers(k),label);
    end
    xlim(ax,[-.025 1.025]);
    xticks(ax,0:.25:1);
    xlabel(ax,'Proportion with Wilson 95% CI');
    heading = "Correct first isolation";
    if j==1, heading = "Healthy alarm"; end
    title(ax,[capitalize(phase),heading]);
    if j==1
        key = legend(ax,'Orientation','horizontal');
        key.Layout.Tile = 'south';
    end
end
save_figure(f,folder,"diagnosis");
end

function plot_criteria(criteria,phases,folder)
[f,tiles,guard] = canvas(1,3,1240,290); %#ok<ASGLU>
title(tiles,'Matched-fault criteria with paired bootstrap 95% intervals');
metrics = unique(criteria.Metric,'stable');
labels = ["15–40 s position RMSE (m)","Squared produced thrust","RMS command rate"];
for j = 1:numel(metrics)
    ax = nexttile(tiles);
    rows = criteria(criteria.Metric==metrics(j),:);
    [~,index] = ismember(rows.Phase,phases);
    profile_axis(ax,capitalize(phases));
    cutoff = xline(ax,rows.UpperLimit(1),'--','Color',[.50 .18 .12], ...
        'LineWidth',1.1,'DisplayName','Upper limit');
    intervals(ax,rows.Mean,rows.CI95Low,rows.CI95High,index,[0 .45 .70],"o","E-B");
    xlim(ax,padded_limits([rows.UpperLimit;rows.CI95Low;rows.CI95High;rows.Mean]));
    xlabel(ax,"E/B ratio");
    if j==1
        xlabel(ax,'E − B (m)');
        key = legend(ax,cutoff,'Orientation','horizontal');
        key.Layout.Tile = 'south';
    end
    title(ax,labels(j));
end
save_figure(f,folder,"matched_criteria");
end

function [f,tiles,guard] = canvas(rows,cols,w,h)
f = figure('Visible','off','Color','white','Position',[30 30 w h]);
guard = onCleanup(@()close(f));
tiles = tiledlayout(f,rows,cols,'TileSpacing','compact','Padding','loose');
end

function profile_axis(ax,profiles)
hold(ax,'on');
grid(ax,'on');
ax.YDir = 'reverse';
ax.FontSize = 10;
ylim(ax,[.5,numel(profiles)+.5]);
yticks(ax,1:numel(profiles));
yticklabels(ax,profiles);
end

function intervals(ax,estimate,low,high,index,color,marker,label)
line(ax,[low(:)';high(:)'],[index(:)';index(:)'],'Color',color,'LineWidth',1.3,'HandleVisibility','off');
plot(ax,estimate,index,marker,'MarkerSize',4.3,'Color',color,'MarkerFaceColor',color,'DisplayName',label);
end

function limits = padded_limits(values)
values = values(isfinite(values));
limits = [min(values),max(values)];
span = diff(limits);
if span==0, span = max(1,abs(limits(1))); end
limits = limits+[-.06,.06]*span;
end

function label = capitalize(text)
label = upper(extractBefore(text,2))+extractAfter(text,1);
end

function save_figure(f,folder,filename)
exportgraphics(f,fullfile(folder,filename+".pdf"),'ContentType','vector','BackgroundColor','white');
exportgraphics(f,fullfile(folder,filename+".png"),'Resolution',300,'BackgroundColor','white');
end
