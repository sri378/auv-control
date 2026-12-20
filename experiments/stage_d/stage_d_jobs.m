function jobs = stage_d_jobs()
profiles = ["Matched","Lag","DeadZone","Exponent","Actuator","Compound","Combined"];
[seed,profile,arm,fault] = ndgrid(8501:8506,1:numel(profiles),1:2,0:1);
names = ["C","E"];
jobs = table(seed(:),reshape(profiles(profile),[],1),reshape(names(arm),[],1), ...
    logical(fault(:)),20*ones(numel(seed),1),false(numel(seed),1), ...
    'VariableNames',{'Seed','Profile','Arm','Fault','Probe_N','OfflineTruthControl'});

% Complete the score/gap histories missing from the recovered primary D1 rows.
[seed,profile,fault,probe] = ndgrid(8501:8506,1:2,0:1,[0 12]);
names = ["Matched","Actuator"];
extra = table(seed(:),reshape(names(profile),[],1),repmat("E",numel(seed),1), ...
    logical(fault(:)),probe(:),false(numel(seed),1),'VariableNames',jobs.Properties.VariableNames);
[seed,profile] = ndgrid(8501:8506,1:3);
names = ["Matched","Actuator","Combined"];
oracle = table(seed(:),reshape(names(profile),[],1),repmat("E",numel(seed),1), ...
    true(numel(seed),1),20*ones(numel(seed),1),true(numel(seed),1), ...
    'VariableNames',jobs.Properties.VariableNames);
jobs = [jobs;extra;oracle];
jobs.ID = compose("%d_%s_%s_F%d_P%d_O%d",jobs.Seed,jobs.Profile,jobs.Arm, ...
    jobs.Fault,jobs.Probe_N,jobs.OfflineTruthControl);
assert(numel(unique(jobs.ID))==height(jobs));
end
