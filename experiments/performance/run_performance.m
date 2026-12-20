function run_performance(phase,shard)
arguments
    phase (1,1) string = "benchmark"
    shard (1,1) double = 0
end
out = fullfile('results','performance');
if ~isfolder(out), mkdir(out); end
switch phase
    case "navigation"
        jobs = jobs_for(["V1","V2","V3","V3Q","V4","Full","Reduced","Zero","Fast"], ...
            [8101 8102 8103],["D","E"]);
    case "gains"
        jobs = jobs_for(["Fast","FastQ","LowGain","HighGain","OuterGain"], ...
            [8111 8112 8113],["A","D","E","Early","Vertical"]);
    case "integration"
        jobs = jobs_for(["V0","V6"],[8131 8132 8133],["D","E","Early","Drag","Vertical","Severe"]);
    case "benchmark"
        jobs = jobs_for(["V0","V6"],177,["A","B","C","D","E"]);
        oracle = jobs_for("V0",177,"D");
        oracle.Oracle = true;
        jobs = [jobs;oracle];
    case "ablation"
        jobs = jobs_for("V"+(0:6),[8121 8122 8123],["A","D","E","Vertical"]);
    case "final"
        jobs = final_jobs();
    case "summarize"
        summarize_performance(out);
        return
    otherwise
        error('AUV:UnknownPhase','Unknown evaluation phase %s.',phase);
end
if shard>0
    count = 4;
    assert(shard==floor(shard) && shard<=count);
    jobs = jobs(shard:count:end,:);
end
prefix = phase;
if shard>0, prefix = prefix+"_"+shard; end
fprintf('%s | MATLAB %s | %d scheduled runs\n',prefix,version,height(jobs));
if phase=="benchmark" && shard==0
    [rows,logs] = performance_rows(jobs);
    save(fullfile(out,'demonstration_logs.mat'),'logs','jobs','-v7');
else
    rows = performance_rows(jobs);
end
writetable(rows,fullfile(out,prefix+"_runs.csv"));
end

function jobs = jobs_for(versions,seeds,conditions)
[j,s,k] = ndgrid(1:numel(versions),1:numel(seeds),1:numel(conditions));
Version = reshape(versions(j),[],1);
Seed = reshape(seeds(s),[],1);
Condition = reshape(conditions(k),[],1);
Adaptive = Condition=="E" | strlength(Condition)>1;
Oracle = false(size(Seed));
jobs = table(Version,Seed,Condition,Adaptive,Oracle);
end

function jobs = final_jobs()
% These seeds are used exclusively after the architecture and gains freeze.
seeds = 9201:9230;
jobs = jobs_for(["V0","V6"],seeds,["A","B","C","D","E"]);
stress = ["Early","Drag","Vertical","Severe"];
for k = 1:numel(stress)
    jobs = [jobs;jobs_for(["V0","V6"],seeds(k:4:end),stress(k))]; %#ok<AGROW>
end
end
