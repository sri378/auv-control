function [c,scenario,plant,mismatch,experiment] = final_case(profile)
arguments
    profile (1,1) string = "Healthy"
end
key = table(profile,"Integral",'VariableNames',{'Profile','Arm'});
[c,scenario,plant,mismatch,experiment] = stage_e_case(key);
end
