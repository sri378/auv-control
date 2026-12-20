function final_validation(root,workspace)
profiles = ["Healthy","FaultOnly","HealthyActuator","FaultActuator", ...
    "Hydro","Current","Transport","Combined"];
seed = 750201;
configs = cell(1,5);
reference = cell(1,5);
for profile = profiles
    job = table(profile,"Integral",'VariableNames',{'Profile','Arm'});
    [reference{:}] = stage_e_reference_case(job);
    [configs{:}] = final_case(profile);
    assert(isequaln(configs,reference),'Final configuration differs for %s.',profile);
    [c,scenario,plant,mismatch,experiment] = deal(configs{:});
    assert(c.stageC.arm=="E" && c.alloc.probeAmplitude==0 && ~scenario.adaptive);
    assert(experiment.stageEMode=="Integral" && ~experiment.offlineTruthControl);
    if profile=="Healthy"
        defaults = cell(1,5);
        [defaults{:}] = final_case();
        assert(isequaln(defaults,configs));
    end

    if profile=="FaultActuator"
        log = run_all();
        assert(log.seed==seed && isequaln(log.case,scenario));
    else
        log = simulate_case(c,scenario,seed,plant,false,mismatch,experiment);
    end
    assert(all(isfinite([log.truth;log.estimate;log.command;log.produced]),'all'));
    assert(all(log.navigationHealth==1,'all') && all(log.probeAmplitude==0));
    verify_archive_row(root,workspace,seed,profile,stage_e_metrics(log,c));

    if profile=="Combined"
        [archivedConfig,archivedScenario,archivedPlant,archivedMismatch,archivedExperiment] = deal(reference{:});
        archived = stage_e_reference_simulate(archivedConfig,archivedScenario,seed, ...
            archivedPlant,false,archivedMismatch,archivedExperiment);
        timing = {'runtime','estimatorTime','replayTime','controlTime'};
        assert(isequaln(rmfield(log,timing),rmfield(archived,timing)), ...
            'Combined final history differs from the pinned Stage E simulation.');
    end
end
fprintf('PASS | Final configurations and archived scientific rows for all eight profiles.\n');
fprintf('PASS | Default demo and exact Combined history against pinned Stage E source.\n');
verify_evaluation(root);
end

function verify_archive_row(root,workspace,seed,profile,metrics)
timing = {'Runtime_s','MeanTime_ms','P95Time_ms','P99Time_ms','MaxTime_ms', ...
    'DeadlineMisses','ReplayMean_ms','ReplayMax_ms','RegulatorMean_ms','RegulatorMax_ms'};
generated = fullfile(workspace,'final_metrics.csv');
writetable(struct2table(rmfield(metrics,timing)),generated);
actual = readtable(generated,'Delimiter',',','VariableNamingRule','preserve');
filename = sprintf('%d_%s_Integral.csv',seed,profile);
path = fullfile(root,'results','stage_e','development',filename);
archived = readtable(path,'Delimiter',',','VariableNamingRule','preserve');
assert(isscalar(archived.Completed) && archived.Completed==1 && archived.Seed==seed && ...
    string(archived.Profile)==profile && string(archived.Arm)=="Integral");
identifiers = {'Seed','Profile','Arm','ID','Completed','Failure'};
expected = setdiff(archived.Properties.VariableNames,[identifiers,timing],'stable');
assert(isequal(actual.Properties.VariableNames,expected),'Metric schema differs for %s.',profile);
for metric = string(expected)
    assert(isequaln(actual.(metric),archived.(metric)), ...
        'Archived scientific metric %s differs for %s.',metric,profile);
end
end

function verify_evaluation(root)
profile = "Combined";
arms = ["historical","model","arrival","replay","final"];
navigation = ["B","C","D","E","E"];
final = cell(1,5);
[final{:}] = final_case(profile);
for j = 1:numel(arms)
    inputs = cell(1,5);
    [inputs{:}] = evaluation_case(arms(j),profile);
    [c,scenario,~,~,experiment] = deal(inputs{:});
    assert(c.stageC.arm==navigation(j));
    assert(isequaln(inputs(3:4),final(3:4)));
    assert(scenario.fault && scenario.adaptive==(arms(j)=="historical"));
    if arms(j)=="final"
        assert(isequaln(inputs,final));
    else
        assert(isempty(fieldnames(experiment)) && ~isfield(c,'stageE'));
    end
end
fprintf('PASS | Five evaluation configurations share the declared scenario plant.\n');
ledger = fullfile(root,'manifests','evaluation','jobs.csv');
if isfile(ledger)
    metadata = run_all("evaluation");
    assert(~metadata.executionEnabled && metadata.jobs>0 && strcmp(metadata.ledger,ledger));
    fprintf('PASS | Evaluation entry point returns read-only ledger metadata.\n');
end
end
