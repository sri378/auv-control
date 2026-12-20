function run_effort_timing(shard,count)
arguments
    shard (1,1) double {mustBePositive,mustBeInteger} = 1
    count (1,1) double {mustBePositive,mustBeInteger} = 1
end
assert(shard<=count);
root = fullfile("results","effort_timing");
out = fullfile(root,"runs");
tapes = fullfile(root,"tapes");
if ~isfolder(out), mkdir(out); end
if ~isfolder(tapes), mkdir(tapes); end
jobs = effort_timing_jobs();
for j = shard:count:height(jobs)
    key = jobs(j,:);
    stem = compose("%d_%s_%s",key.Seed,key.Profile,key.Policy);
    dest = fullfile(out,stem+".csv");
    if isfile(dest), continue; end
    status = table(true,"",'VariableNames',{'Completed','Failure'});
    try
        [c,scenario,plant,mismatch,experiment] = effort_timing_case(key.Profile,key.Policy);
        log = simulate_case(c,scenario,key.Seed,plant,false,mismatch,experiment);
        values = effort_timing_metrics(log,c);
        if experiment.captureNav
            tape = log.navTape;
            save(fullfile(tapes,stem+".mat"),'tape');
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
    fprintf('%d/%d %s completed=%d\n',j,height(jobs),stem,row.Completed);
end
end
