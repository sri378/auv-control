function run_stage_d_mechanisms(shard,count)
arguments
    shard (1,1) double {mustBeInteger,mustBePositive} = 1
    count (1,1) double {mustBeInteger,mustBePositive} = 1
end
assert(shard<=count);
root = fullfile("results","stage_d");
folders = ["mechanisms","decisions","traces"];
for name=folders
    path = fullfile(root,name);
    if ~isfolder(path), mkdir(path); end
end
jobs = stage_d_jobs();
for j=shard:count:height(jobs)
    key = jobs(j,:);
    dest = fullfile(root,"mechanisms",key.ID+".csv");
    if isfile(dest), continue; end
    status = table(true,"",'VariableNames',{'Completed','Failure'});
    try
        [nominal,scenario,physical,mismatch,experiment] = stage_d_case(key);
        log = simulate_case(nominal,scenario,key.Seed,physical,false,mismatch,experiment);
        [values,decisions] = stage_d_metrics(log,nominal);
        writetable(decisions,fullfile(root,"decisions",key.ID+".csv"));
        traceCase = ismember(key.Profile,["Matched","Actuator"]);
        if key.Seed==8501 && traceCase && key.Arm=="E" && key.Probe_N==20 && ~key.OfflineTruthControl
            % Preserve model inputs without copying unrelated benchmark seed declarations.
            fields = fieldnames(nominal);
            seedFields = fields(endsWith(lower(string(fields)),["seed","seeds"]));
            nominal = rmfield(nominal,seedFields);
            physical = rmfield(physical,seedFields);
            save(fullfile(root,"traces",key.ID+".mat"),'log','nominal','physical','mismatch','-v7');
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
    fprintf('%d/%d %s completed=%d\n',j,height(jobs),key.ID,row.Completed);
end
end
