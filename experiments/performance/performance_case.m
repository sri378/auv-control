function [scenario,plant] = performance_case(c, name)
cases = scenarios;
plant = plant_config(c);
if strlength(name)==1
    scenario = cases(char(name)-'A'+1);
    return
end
scenario = cases(4);
scenario.id = name;
switch name
    case "T3"
        scenario.faultIndex = 3;
    case "T2Light"
        scenario.loss = 0.45;
    case "Early"
        scenario.faultTime = 11;
        scenario.faultIndex = 1;
        plant.current = 0.55*plant.current;
    case "Drag"
        scenario.faultTime = 17;
        scenario.loss = 0.50;
        plant.current = 1.5*plant.current;
        plant.linearDrag = 1.15*plant.linearDrag;
        plant.quadDrag = 1.15*plant.quadDrag;
    case "Vertical"
        scenario.faultTime = 19;
        scenario.faultIndex = 5;
        scenario.loss = 0.60;
        plant.current = 1.2*plant.current+[0;0.035;0];
        plant.MA = 1.10*plant.MA;
        plant.M = plant.MRB+plant.MA;
        plant.massFactor = chol(plant.M);
    case "Severe"
        scenario.faultTime = 13;
        scenario.faultIndex = 8;
        scenario.loss = 0.85;
        plant.current = [0.19;0.04;-0.035];
        plant.thruster.lag = 1.12*plant.thruster.lag;
    otherwise
        error('AUV:UnknownCondition','Unknown condition %s.',name);
end
end
