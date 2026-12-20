function jobs = robustness_jobs()
% Prespecified development manifest. Each case uses the same seed in both arms.
seeds = (8501:8506)';
familyNames = ["Hydrodynamics","Actuator","Current","Sensors"];
levels = [zeros(1,4);kron(eye(4),(1:3)');2*ones(1,4);3*ones(1,4)];
families = ["Matched";repelem(familyNames(:),3);"Combined";"Combined"];
severity = max(levels,[],2);
[version,condition,seed,profile] = ndgrid(1:2,1:2,1:numel(seeds),1:numel(families));
versions = ["V1";"StageAGuarded"];
conditions = ["A";"E"];
jobs = make_table(versions(version(:)),conditions(condition(:)),seeds(seed(:)),profile(:));
% No wrench feedback to the EKF, with the same Stage A observer and allocation.
profiles = find(families=="Matched" | (families=="Actuator" & severity>=2) ...
     | (families=="Combined" & severity==3));
[seed,profile] = ndgrid(1:numel(seeds),profiles);
n = numel(seed);
jobs = [jobs;make_table(repmat("StageANominalWrench",n,1),repmat("E",n,1), ...
    seeds(seed(:)),profile(:))];
assert(height(jobs)==384 && numel(unique(jobs.Seed))==6 && ~any(ismember(jobs.Seed,9201:9230)));

    function t = make_table(Version,Condition,Seed,profile)
        Adaptive = Condition=="E";
        Oracle = false(size(Seed));
        Family = families(profile);
        Severity = severity(profile);
        t = [table(Version,Seed,Condition,Adaptive,Oracle,Family,Severity), ...
            array2table(levels(profile,:),'VariableNames',{'HydroLevel','ActuatorLevel','CurrentLevel','SensorLevel'})];
    end
end
