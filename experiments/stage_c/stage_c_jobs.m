function jobs=stage_c_jobs(phase)
% A balanced incomplete confirmation design limits expensive full plant runs.
switch string(phase)
    case "development"
        seeds=8501:8506;
        profiles=["Healthy","Matched","HealthyActuator","Actuator","Delay","Loss", ...
            "Transport","HydroCurrent","Compound","Outage"];
        arms="ABCDE";
    case "confirmation"
        seeds=730001:730030;
        profiles=["Matched","Actuator","Transport"];
        arms="ABCDE";
    otherwise
        error('Unknown development phase.');
end
rows=cell(0,3);
for i=1:numel(seeds)
    for j=1:numel(profiles)
        if phase=="confirmation" && mod(i-1,3)+1~=j, continue; end
        for arm=char(arms)
            rows(end+1,:)={seeds(i),profiles(j),string(arm)}; %#ok<AGROW>
        end
    end
end
jobs=cell2table(rows,'VariableNames',{'Seed','Profile','Arm'});
end
