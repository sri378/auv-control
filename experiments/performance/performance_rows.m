function [rows,logs] = performance_rows(specs,setup)
% Run every scheduled row, retaining failures and their identifiers.
if nargin < 2, setup = @nominal_setup; end
rows = [];
logs = cell(0,1);
if nargout>1, logs = cell(height(specs),1); end
for k = 1:height(specs)
    s = specs(k,:);
    [c,scenario,plant,mismatch] = setup(s);
    started = tic;
    try
        log = simulate_case(c,scenario,s.Seed,plant,s.Oracle,mismatch);
        assert_complete_log(log);
        row = benchmark_metrics(log,c);
        if nargout>1, logs{k} = log; end
    catch failure
        % Construct a schema-compatible failure row using a finite fixture.
        row = failed_row(c,scenario,s.Seed);
        row.Runtime_s = toc(started);
        row.Failure = string(failure.identifier)+": "+string(failure.message);
        fprintf(2,'FAIL %s %s seed %d: %s\n',s.Version,s.Condition,s.Seed,row.Failure);
    end
    if isempty(rows), rows = repmat(row,height(specs),1); end
    rows(k) = row;
    fprintf('%s %s %d adapt=%d | %.4f m | NEES %.1f | delay %.2f s | %.0f N^2 s\n', ...
        s.Version,s.Condition,s.Seed,s.Adaptive,row.PositionPostOnsetRMSE_m,row.NEES, ...
        row.DetectionDelay_s,row.SquaredProducedThrust_N2s);
end
rows = [specs,removevars(struct2table(rows),["Case","Seed"])];
end

function [c,scenario,plant,mismatch] = nominal_setup(s)
c = performance_config(s.Version);
[scenario,plant] = performance_case(c,s.Condition);
scenario.adaptive = s.Adaptive;
mismatch = [];
end

function row = failed_row(c,scenario,seed)
% Use a short synthetic log to keep metric column names in one place.
t = [0,round(scenario.faultTime/c.dt)*c.dt,c.duration];
zero = zeros(1,3);
sample = struct('trackingError',zeros(6,3),'estimationError',zeros(18,3), ...
    'sensor',true(4,3),'time',t,'case',scenario,'drop',false(1,3),'produced',zeros(8,3), ...
    'wrench',zeros(6,3),'actualWrench',zeros(6,3),'faultIndex',zero,'detection',-1, ...
    'command',zeros(8,3),'seed',seed,'health',ones(8,3),'trueHealth',ones(8,3), ...
    'infeasible',false(1,3),'identifiable',false(1,3),'minSingular',zero, ...
    'nees',zero,'nis',zeros(4,3),'sigma',ones(18,3),'runtime',0);
row = benchmark_metrics(sample,c);
fields = fieldnames(row);
for j = 1:numel(fields)
    key = fields{j};
    if isnumeric(row.(key)), row.(key) = -1; end
    if islogical(row.(key)), row.(key) = false; end
end
row.Seed = seed;
row.FaultInjected = scenario.fault;
row.InjectedThruster = scenario.faultIndex*scenario.fault;
row.InjectedLoss = scenario.loss*scenario.fault;
row.EvaluationStart_s = t(2);
row.FaultOnset_s = t(2)*scenario.fault-(~scenario.fault);
end
