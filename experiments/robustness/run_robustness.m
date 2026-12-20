function run_robustness(shard)
arguments
    shard (1,1) double {mustBeInteger,mustBeInRange(shard,0,6)} = 0
end
out = fullfile('results','robustness');
if ~isfolder(out), mkdir(out); end
jobs = robustness_jobs();
if shard==0
    writetable(jobs,fullfile(out,'manifest.csv'));
    robustness_summary(out,jobs);
else
    jobs = jobs(shard:6:end,:);
    fprintf('Robustness development shard %d | %d runs | MATLAB %s\n',shard,height(jobs),version);
    rows = performance_rows(jobs,@robustness_case);
    writetable(rows,fullfile(out,"shard_"+shard+"_runs.csv"));
end
end
