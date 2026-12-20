function [c,scenario,plant,mismatch,experiment] = evaluation_case(arm,profile)
arguments
    arm (1,1) string {mustBeMember(arm,["historical","model","arrival","replay","final"])}
    profile (1,1) string
end
[c,scenario,plant,mismatch,experiment] = final_case(profile);
if arm == "final", return; end

experiment = struct;
c = rmfield(c,'stageE');
switch arm
    case "historical"
        reference = performance_config("StageAGuarded");
        c.alloc = reference.alloc;
        c.ekf = reference.ekf;
        c.stageC.arm = "B";
        scenario.adaptive = scenario.fault;
    case "model"
        c.stageC.arm = "C";
    case "arrival"
        c.stageC.arm = "D";
    case "replay"
        c.stageC.arm = "E";
end
end
