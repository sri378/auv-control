function run_stage_e(phase,shard,count)
arguments
    phase (1,1) string
    shard (1,1) double {mustBeInteger,mustBePositive} = 1
    count (1,1) double {mustBeInteger,mustBePositive} = 1
end
assert(shard<=count);
root = fullfile("results","stage_e");
out = fullfile(root,phase);
if ~isfolder(out), mkdir(out); end
jobs = stage_e_jobs(phase);
for j=shard:count:height(jobs)
    key = jobs(j,:);
    dest = fullfile(out,key.ID+".csv");
    if isfile(dest), continue; end
    status = table(true,"",'VariableNames',{'Completed','Failure'});
    try
        [c,scenario,plant,mismatch,experiment] = stage_e_case(key);
        log = simulate_case(c,scenario,key.Seed,plant,false,mismatch,experiment);
        values = stage_e_metrics(log,c);
        if phase=="gate" && endsWith(key.Arm,"True")
            authority = stage_e_authority(log,c,plant,mismatch);
            for name = string(fieldnames(authority))'
                values.(name) = authority.(name);
            end
        end
        row = [key,status,struct2table(values)];
    catch failure
        status.Completed = false;
        status.Failure = replace(string(getReport(failure,'basic','hyperlinks','off')),newline," ");
        row = [key,status];
        fprintf(2,'%s\n',getReport(failure,'extended','hyperlinks','off'));
    end
    tmp = dest+".partial";
    writetable(row,tmp,'FileType','text');
    movefile(tmp,dest);
    fprintf('%d/%d %s completed=%d\n',j,height(jobs),key.ID,status.Completed);
end
end
