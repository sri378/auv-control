function run_monte_carlo()
% Stage 6b. Smoke first, then independent evaluation and secondary fault cases.
c = config;
cases = scenarios;
if ~isfolder('results'), mkdir('results'); end
if ~isfolder('figures'), mkdir('figures'); end
diary(fullfile('results','monte_carlo_execution.log'));
finish = onCleanup(@() diary('off')); %#ok<NASGU>
fprintf('\nStage 6b | Monte Carlo, MATLAB %s\n',version);
template = simulate_case(c,cases(1),c.smokeSeeds(1));
template = benchmark_metrics(template,c);
smoke = evaluate(c,cases,c.smokeSeeds,template);
writetable(smoke,fullfile('results','smoke_runs.csv'));
assert(all(smoke.Completed),'AUV:Smoke','A smoke run failed. Inspect smoke_runs.csv.');
runs = evaluate(c,cases,c.finalSeeds,template);
writetable(runs,fullfile('results','monte_carlo_runs.csv'));
summary = summarize(runs);
writetable(summary,fullfile('results','monte_carlo_summary.csv'));
pairs = paired(runs,c.finalSeeds);
writetable(pairs,fullfile('results','monte_carlo_paired.csv'));
metrics = ["PairedValid","OverallImprovement_m","PostFaultImprovement_m","PostFaultImprovement_pct"];
pairStats = describe(pairs,metrics,"D minus E");
writetable(pairStats,fullfile('results','monte_carlo_paired_summary.csv'));
secondary = repmat(cases([4 5]),1,5);
faults = [2 0.45;2 0.90;1 0.70;5 0.70;8 0.70];
for j = 1:5
    for k = 1:2
        idx = 2*j+k-2;
        secondary(idx).id = secondary(idx).id+"-T"+faults(j,1)+"-L"+round(100*faults(j,2));
        secondary(idx).faultIndex = faults(j,1);
        secondary(idx).loss = faults(j,2);
    end
end
sweep = evaluate(c,secondary,4301:4303,template);
writetable(sweep,fullfile('results','secondary_fault_runs.csv'));
writetable(summarize(sweep),fullfile('results','secondary_fault_summary.csv'));
plot_results(runs,c,"montecarlo");
valid = pairs.PairedValid;
fprintf('Complete matched D/E pairs: %d/%d | mean post-fault improvement %.4f m\n', ...
    sum(valid),height(pairs),mean(pairs.PostFaultImprovement_m(valid)));
fprintf('Failed or unstable main runs: %d/%d | secondary: %d/%d\n', ...
    sum(~runs.Completed),height(runs),sum(~sweep.Completed),height(sweep));
end

function runs = evaluate(c,cases,seeds,template)
rows = repmat(template,numel(seeds)*numel(cases),1);
idx = 0;
allStarted = tic;
for seed = seeds
    for j = 1:numel(cases)
        idx = idx+1;
        scenario = cases(j);
        runStarted = tic;
        try
            log = simulate_case(c,scenario,seed);
            assert_complete_log(log);
            rows(idx) = benchmark_metrics(log,c);
        catch failure
            item = template;
            fields = fieldnames(item);
            for k = 1:numel(fields)
                name = fields{k};
                if isnumeric(item.(name))
                    item.(name) = -1;
                elseif islogical(item.(name))
                    item.(name) = false;
                end
            end
            item.Case = scenario.id;
            item.Seed = seed;
            item.Failure = string(failure.identifier)+": "+string(failure.message);
            item.Runtime_s = toc(runStarted);
            item.FaultInjected = scenario.fault;
            item.InjectedThruster = scenario.faultIndex*scenario.fault;
            item.InjectedLoss = scenario.loss*scenario.fault;
            item.EvaluationStart_s = round(scenario.faultTime/c.dt)*c.dt;
            item.FaultOnset_s = item.EvaluationStart_s*scenario.fault-(~scenario.fault);
            rows(idx) = item;
            fprintf('FAIL %s seed %d %s\n',scenario.id,seed,item.Failure);
        end
    end
    fprintf('Seed %d complete (%d/%d runs, %.1f s)\n',seed,idx,numel(rows),toc(allStarted));
end
runs = struct2table(rows);
end

function summary = summarize(runs)
names = string(runs.Properties.VariableNames);
names = setdiff(names,["Case","Seed","Failure","FaultInjected","InjectedLoss","InjectedThruster","DetectedThruster","FaultOnset_s","EvaluationStart_s"],'stable');
cases = unique(runs.Case,'stable');
for j = 1:numel(cases)
    tablePart{j} = describe(runs(runs.Case==cases(j),:),names,cases(j)); %#ok<AGROW>
end
summary = vertcat(tablePart{:});
end

function summary = describe(rows,names,group)
m = numel(names);
stats = -ones(m,5);
count = zeros(m,1);
for j = 1:m
    name = names(j);
    eligible = true(height(rows),1);
    val = double(rows.(name));
    if ismember('Completed',rows.Properties.VariableNames) && name~="Completed"
        eligible = rows.Completed & val>=0;
        if ismember(name,["FaultDetected","FaultIsolated"])
            eligible = rows.FaultInjected;
            val(~rows.Completed) = 0;
        end
    elseif ismember('PairedValid',rows.Properties.VariableNames) && name~="PairedValid"
        eligible = rows.PairedValid;
    end
    x = val(eligible);
    count(j) = numel(x);
    if ~isempty(x)
        stats(j,:) = [mean(x),std(x),median(x),min(x),max(x)];
    end
end
summary = [table(repmat(group,m,1),names(:),count,repmat(height(rows),m,1), ...
                 'VariableNames',{'Group','Metric','ValidRuns','ScheduledRuns'}), ...
    array2table(stats,'VariableNames',{'Mean','Std','Median','Min','Max'})];
end

function output = paired(runs,seeds)
d = runs(runs.Case=="D",:);
e = runs(runs.Case=="E",:);
assert(isequal(d.Seed,e.Seed) && isequal(d.Seed,seeds(:)));
good = d.Completed & e.Completed;
overall = d.PositionRMSE_m-e.PositionRMSE_m;
post = d.PositionPostOnsetRMSE_m-e.PositionPostOnsetRMSE_m;
percent = 100*post./d.PositionPostOnsetRMSE_m;
overall(~good) = -1;
post(~good) = -1;
percent(~good) = -1;
output = table(d.Seed,good,overall,post,percent,good & post>0, ...
    'VariableNames',{'Seed','PairedValid','OverallImprovement_m','PostFaultImprovement_m', ...
                     'PostFaultImprovement_pct','AdaptiveWonPostFault'});
end
