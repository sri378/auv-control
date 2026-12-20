function [c,scenario,plant,mismatch,experiment] = effort_timing_case(profile,policy)
[c,scenario,plant,mismatch] = stage_c_case("E",profile);
experiment = struct('taperProbe',policy=="LatchTaper", ...
    'captureNav',policy=="Fixed20" && ismember(profile,["Matched","Transport"]));
switch policy
    case {"Fixed20","LatchTaper"}
        return
    case {"Fixed12","Effort12"}
        c.alloc.probeAmplitude = 12;
    case "Fixed0"
        c.alloc.probeAmplitude = 0;
    case "Effort20"
        % The common objective is adjusted below.
    otherwise
        error('AUV:EffortStudy','Unknown allocation policy %s.',policy);
end
if ismember(policy,["Effort20","Effort12"])
    c.alloc.effort = 5*c.alloc.effort;
end
end
