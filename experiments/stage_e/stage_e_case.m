function [c,scenario,plant,mismatch,experiment] = stage_e_case(job)
[c,scenario,plant,~] = stage_c_case("E","Healthy");
scenario.fault = ismember(job.Profile,["FaultOnly","FaultActuator","Combined"]);
scenario.dropout = false;
plant.current = c.modelCurrent;
scenario.id = job.Profile;
c.alloc.probeAmplitude = 0;
levels = zeros(1,4);
switch job.Profile
    case {"Healthy","FaultOnly"}
    case {"HealthyActuator","FaultActuator"}
        levels(2) = 3;
    case "Hydro"
        levels(1) = 3;
    case "Current"
        levels(3) = 3;
    case "Transport"
        levels(4) = 3;
    case "Combined"
        levels(:) = 3;
    otherwise
        error('AUV:StageEProfile','Unknown Stage E profile %s.',job.Profile);
end
mismatch = mismatch_spec(levels);
c.stageE.studyArm = job.Arm;
experiment = struct('stageEMode',job.Arm,'offlineTruthControl',endsWith(job.Arm,"True"));
if job.Arm=="DOBSlow"
    experiment.stageEMode = "DOB";
    experiment.dobTimeConstant = 2/3;
elseif ismember('DOBTimeConstant_s',job.Properties.VariableNames)
    experiment.dobTimeConstant = job.DOBTimeConstant_s;
end
end
