function run_stage_c(phase,shard,count)
arguments
    phase (1,1) string {mustBeMember(phase,["development","confirmation"])}
    shard (1,1) double {mustBeInteger,mustBePositive} = 1
    count (1,1) double {mustBeInteger,mustBePositive} = 1
end
assert(shard<=count);
out=fullfile('results','stage_c',phase);
if ~isfolder(out), mkdir(out); end
jobs=stage_c_jobs(phase);
for i=shard:count:height(jobs)
    job=jobs(i,:);
    file=fullfile(out,sprintf('%06d_%s_%s.csv',job.Seed,job.Profile,job.Arm));
    if isfile(file), continue; end % All outcomes, including failures, are final.
    started=tic;
    try
        [c,sc,plant,m]=stage_c_case(job.Arm,job.Profile);
        log=simulate_case(c,sc,job.Seed,plant,false,m);
        duration_ms=1000*log.estimatorTime;
        late=isfinite(duration_ms) & duration_ms>1000*c.dt*c.period.imu;
        if any(late)
            timingDir=fullfile(out,'overruns');
            if ~isfolder(timingDir), mkdir(timingDir); end
            [~,stem]=fileparts(file);
            timing=table(log.time(late)',duration_ms(late)',1000*log.replayTime(late)', ...
                'VariableNames',{'Epoch_s','Estimator_ms','Replay_ms'});
            writetable(timing,fullfile(timingDir,string(stem)+".csv"));
        end
        values=stage_c_metrics(log,c);
        if phase=="confirmation"
            extra=stage_c_ellipsoid_coverage(log,c);
            for key=string(fieldnames(extra))'
                values.(key)=extra.(key);
            end
        end
        record=[job,table(true,"",'VariableNames',{'Completed','Failure'}),struct2table(values)];
    catch err
        message=string(getReport(err,'basic','hyperlinks','off'));
        record=[job,table(false,replace(message,newline,' '),'VariableNames',{'Completed','Failure'})];
        fprintf(2,'%s\n',getReport(err,'extended','hyperlinks','off'));
    end
    tmp=file+".partial";
    writetable(record,tmp,'FileType','text');
    movefile(tmp,file);
    fprintf('%d/%d %d %s %s completed=%d %.2fs\n',i,height(jobs),job.Seed,job.Profile,job.Arm,record.Completed,toc(started));
end
end
