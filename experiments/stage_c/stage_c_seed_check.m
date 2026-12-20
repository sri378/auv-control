function ledger=stage_c_seed_check()
% Read only named historical development tables. Reserved intervals were
% declared in the legacy protocols. No evaluation output is needed for this check.
files=["results/smoke_runs.csv","results/benchmark_metrics.csv", ...
    "results/robustness/runs.csv","results/stage_a/development_runs.csv", ...
    "results/stage_a/guard_comparison/development_runs.csv"];
for phase=["ablation","navigation","gains","integration","benchmark"]
    files(end+1)="results/performance/"+phase+"_runs.csv";
end
ledger=table('Size',[0 2],'VariableTypes',{'string','double'},'VariableNames',{'Source','Seed'});
for file=files
    if isfile(file)
        options=detectImportOptions(file);
        options.SelectedVariableNames={'Seed'};
        t=readtable(file,options);
        values=unique(t.Seed);
    elseif startsWith(file,"results/performance/")
        % These generated development summaries were available at freeze time.
        snapshot=readtable("results/stage_c/prior_development.csv",'TextType','string');
        values=unique(snapshot.Seed(snapshot.Source==file));
        assert(~isempty(values),'Missing development seed provenance for %s',file);
        fprintf('Using archived development seed extract for %s.\n',file);
    else
        error('Missing development archive %s',file);
    end
    ledger=[ledger;table(repmat(file,numel(values),1),values,'VariableNames',{'Source','Seed'})]; %#ok<AGROW>
end
fresh=unique(stage_c_jobs("confirmation").Seed);
assert(numel(fresh)==30 && ~any(ismember(fresh,ledger.Seed)));
assert(all(fresh>100000)); % Disjoint namespace above both legacy reservations.
end
