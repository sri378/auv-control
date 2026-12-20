function output = run_all(mode)
arguments
    mode (1,1) string {mustBeMember(mode,["demo","validation","evaluation"])} = "demo"
end
addpath(fullfile(fileparts(mfilename('fullpath')),'src'));
setup_paths();
switch mode
    case "demo"
        [c,scenario,plant,mismatch,experiment] = final_case("FaultActuator");
        output = simulate_case(c,scenario,750201,plant,false,mismatch,experiment);
        metrics = stage_e_metrics(output,c);
        fprintf('Final PI demonstration | %s | seed %d | post-onset RMSE %.4f m\n', ...
            scenario.id,output.seed,metrics.PositionPostOnsetRMSE_m);
    case "validation"
        run_tests();
        output = [];
    case "evaluation"
        root = fileparts(mfilename('fullpath'));
        ledger = fullfile(root,'manifests','evaluation','jobs.csv');
        assert(isfile(ledger),'AUV:EvaluationManifest','The evaluation job ledger is absent.');
        jobs = readtable(ledger,'Delimiter',',','VariableNamingRule','preserve');
        output = struct('ledger',ledger,'jobs',height(jobs),'executionEnabled',false);
        fprintf('Preregistered evaluation | %d planned rows | execution disabled\n',output.jobs);
end
end
