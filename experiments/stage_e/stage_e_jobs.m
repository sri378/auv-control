function jobs = stage_e_jobs(phase)
switch string(phase)
    case "gate"
        seeds = 750101:750106;
        profiles = ["Healthy","FaultOnly","HealthyActuator","FaultActuator"];
        arms = ["OriginalTrue","IntegralTrue","OracleTrue","Integral","Oracle"];
    case "development"
        seeds = 750201:750206;
        profiles = ["Healthy","FaultOnly","HealthyActuator","FaultActuator","Hydro","Current","Transport","Combined"];
        arms = ["Original","Integral","DOB"];
    case "refinement"
        seeds = 750251:750256;
        profiles = ["Healthy","FaultOnly","FaultActuator","Combined"];
        arms = ["Integral","DOB","DOBSlow"];
    case "confirmation"
        seeds = 750301:750308;
        profiles = ["Healthy","FaultOnly","FaultActuator","Current","Combined"];
        arms = ["Integral","DOB"];
    otherwise
        error('AUV:StageEPhase','Unknown Stage E phase %s.',phase);
end
[s,p,a] = ndgrid(seeds,1:numel(profiles),1:numel(arms));
jobs = table(s(:),reshape(profiles(p),[],1),reshape(arms(a),[],1), ...
    'VariableNames',{'Seed','Profile','Arm'});
jobs.ID = compose("%d_%s_%s",jobs.Seed,jobs.Profile,jobs.Arm);
if phase=="confirmation"
    selected = readtable(fullfile("results","stage_e","selection.csv"), ...
        "Delimiter",",","VariableNamingRule","preserve");
    assert(height(selected)==1 && ismember(selected.TimeConstant_s,[.35,2/3]));
    jobs.DOBTimeConstant_s = .35*ones(height(jobs),1);
    jobs.DOBTimeConstant_s(jobs.Arm=="DOB") = selected.TimeConstant_s;
end
assert(numel(unique(jobs.ID))==height(jobs));
end
