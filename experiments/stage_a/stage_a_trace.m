function stage_a_trace(reuse)
% Reproduce the development demonstration and collect causal detector traces.
if nargin==0, reuse = false; end
out = fullfile('results','stage_a');
if ~isfolder(out), mkdir(out); end
if reuse
    saved = load(fullfile(out,'trace_logs.mat'),'runs','labels');
    runs = saved.runs;
    labels = saved.labels;
else
    cases = scenarios;
    labels = ["V"+(0:6),"StageA","Healthy0","Healthy12","Healthy20","Fault0","Fault12","Fault20"];
    runs = cell(size(labels));
    for j = 1:numel(labels)
        name = labels(j);
        scenario = cases(5);
        c = performance_config("V6");
        if startsWith(name,"V") || name=="StageA"
            c = performance_config(name);
        elseif startsWith(name,"Healthy")
            scenario = cases(1);
            c.alloc.probeAmplitude = str2double(extractAfter(name,"Healthy"));
            c.alloc.probeAfter = c.alloc.probeAmplitude;
        else
            c.alloc.probeAmplitude = str2double(extractAfter(name,"Fault"));
            c.alloc.probeAfter = c.alloc.probeAmplitude;
        end
        c.obs.trace = true;
        runs{j} = simulate_case(c,scenario,177);
        assert_complete_log(runs{j});
        item = benchmark_metrics(runs{j},c);
        row = struct2table(item);
        row.Version = name;
        if j==1, metrics = row; else, metrics = [metrics;row]; end %#ok<AGROW>
        fprintf('%s | latch T%d at %.2f s | post-fault %.4f m\n',name,item.DetectedThruster,runs{j}.detection,item.PositionPostOnsetRMSE_m);
    end
    save(fullfile(out,'trace_logs.mat'),'runs','labels','-v7');
    writetable(metrics,fullfile(out,'seed177_metrics.csv'));
end

v6 = runs{labels=="V6"};
c = performance_config("V6");
c.obs.trace = true;
p = plant_config(c);
ideal = zeros(size(v6.imuMeasurement));
for k = find(v6.sensor(1,:) & v6.time<=17)
    [~,terms] = auv_dynamics(v6.truth(1:12,k),v6.actualWrench(:,k),p,p.current);
    ideal(:,k) = [terms.specificForce;v6.truth(10:12,k)]+v6.truth(13:18,k);
end
copies = {"V6TruthState",v6.truth,v6.imuMeasurement; ...
          "V6EstimatedStateReplay",v6.estimate,v6.imuMeasurement; ...
          "V6TruthStateIdealIMU",v6.truth,ideal};
decisionRows = cell(1,numel(runs)+size(copies,1));
for j = 1:numel(runs)
    decisionRows{j} = decision_table(labels(j),runs{j}.observerDecisions);
end
for j = 1:size(copies,1)
    obs = [];
    samples = find(v6.sensor(1,:));
    records = zeros(0,27);
    dt = c.dt*c.period.imu;
    for k = samples(samples<=round(17/c.dt)+1)
        obs = fault_observer(obs,copies{j,2}(:,k),copies{j,3}(:,k), ...
            v6.shaftEstimate(:,k),dt,v6.time(k),c,v6.intervalShaftEstimate(:,k));
        if isfield(obs,'hypothesisWinner') && mod(obs.count,round(c.obs.interval/dt))==0
            records(end+1,:) = [v6.time(k),obs.hypothesisWinner,obs.candidate,obs.streak, ...
                obs.index,obs.score,obs.gap,obs.singular(end),v6.probeAmplitude(k), ...
                obs.hypothesisScores',obs.hypothesisLosses',obs.health(2:3)']; %#ok<AGROW>
        end
    end
    if copies{j,1}=="V6EstimatedStateReplay"
        source = v6.observerDecisions(v6.observerDecisions(:,1)<=17,:);
        cols = [1:8,10:27];
        assert(isequal(source(:,cols),records(:,cols)));
    end
    decisionRows{numel(runs)+j} = decision_table(copies{j,1},records);
end
writetable(vertcat(decisionRows{:}),fullfile(out,'detector_trace.csv'));
end

function rows = decision_table(name,values)
cols = ["Time_s","Winner","QualifiedCandidate","Streak","LatchedThruster","Score","Gap", ...
    "ObserverSigmaMin","ProbeAmplitude_N","ScoreT"+(1:8),"LossT"+(1:8),"HealthT2","HealthT3"];
rows = addvars(array2table(values,'VariableNames',cols),repmat(string(name),size(values,1),1), ...
    'Before',1,'NewVariableNames','Run');
end
