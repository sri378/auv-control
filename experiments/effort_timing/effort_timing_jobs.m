function jobs = effort_timing_jobs()
[seed,profile,policy] = ndgrid(8501:8506,1:5,1:6);
profiles = ["Matched","Healthy","Actuator","HealthyActuator","Transport"];
policies = ["Fixed20","Fixed12","Fixed0","LatchTaper","Effort20","Effort12"];
jobs = table(seed(:),reshape(profiles(profile),[],1),reshape(policies(policy),[],1), ...
    'VariableNames',{'Seed','Profile','Policy'});
end
