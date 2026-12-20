function run_stage_a(shard,batch)
arguments
    shard (1,1) double {mustBeInteger,mustBeInRange(shard,0,4)} = 0
    batch (1,1) string {mustBeMember(batch,["primary","guard"])} = "primary"
end
out = fullfile('results','stage_a');
if batch=="guard", out = fullfile(out,'guard_comparison'); end
if ~isfolder(out), mkdir(out); end
if shard==0
    stage_a_summary(out,batch);
    return
end
% Locked development manifest, independent of the archived and holdout seeds.
seeds = (8301:8330)';
versions = ["V6";"StageA"];
if batch=="guard"
    seeds = (8361:8390)';
    versions = ["V6";"StageA";"StageAGuarded"];
end
secondary = repmat("T3",30,1);
secondary(2:2:end) = "T2Light";
Seed = repelem(repmat(seeds,3,1),numel(versions));
Condition = repelem([repmat("A",30,1);repmat("E",30,1);secondary],numel(versions));
Version = repmat(versions,90,1);
Adaptive = Condition~="A";
Oracle = false(size(Seed));
jobs = table(Version,Seed,Condition,Adaptive,Oracle);
jobs = jobs(shard:4:end,:);
rows = performance_rows(jobs);
writetable(rows,fullfile(out,"dev_"+shard+"_runs.csv"));
end
