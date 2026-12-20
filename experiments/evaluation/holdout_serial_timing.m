function holdout_serial_timing(root)
arguments
    root (1,1) string = string(pwd)
end
base = fullfile(root,'results','evaluation');
out = fullfile(base,'serial');
if ~isfolder(out), mkdir(out); end
fprintf('Serial MATLAB %s, %s, maxNumCompThreads=%d\n',version,computer,maxNumCompThreads);
assert(maxNumCompThreads==1,'Holdout:Threads','Use -singleCompThread.');
for seed = 9201:9203
    for profile = ["Healthy","Transport","Combined"]
        id = compose("eval_v1_%d_%s_final",seed,profile);
        data = load(fullfile(base,'tapes',id+".mat"),'tape');
        tape = data.tape;
        validate_tape(tape);
        order = ["arrival","replay"];
        if seed==9202, order = fliplr(order); end
        for mode = order
            path = fullfile(out,id+"_"+mode+"_reference.mat");
            if isfile(path)
                loaded = load(path,'reference');
                references.(mode) = loaded.reference;
            else
                reference = traverse(tape,mode,false);
                atomic_reference(path,reference);
                references.(mode) = reference;
            end
            traverse(tape,mode,false);
        end
        for trial = 1:2
            for mode = order
                prefix = fullfile(out,id+"_"+mode+"_"+trial);
                if isfile(prefix+"_summary.csv")
                    validate_record(prefix,seed,profile,mode,trial,numel(tape.packets));
                    continue
                end
                [actual,samples,init] = traverse(tape,mode,true);
                if ~isequaln(actual,references.(mode))
                    atomic_reference(prefix+"_mismatch.mat",actual);
                    error('Holdout:SerialMismatch','Timed traversal differs from %s reference for %s.',mode,id);
                end
                t = samples.Navigation_ms;
                ranked = sort(t);
                n = numel(t);
                firstWithInit = t(1)+init;
                row = table(id,seed,profile,mode,trial,n,init,t(1),mean(t), ...
                    ranked(ceil(.95*n)),ranked(ceil(.99*n)),max(t),sum(t>10), ...
                    sum(samples.ReplayedSteps>0),max(samples.LogicalBytes),true,firstWithInit, ...
                    max([firstWithInit;t(2:end)]),sum(t(2:end)>10)+(firstWithInit>10), ...
                    'VariableNames',{'TapeID','Seed','Profile','Mode','Repetition','Epochs', ...
                    'FilterInit_ms','FirstEpoch_ms','Mean_ms','P95_ms','P99_ms','Max_ms', ...
                    'DeadlineMisses','ReplayCalls','PeakLogicalBytes','ExactReferenceMatch', ...
                    'InitPlusFirstEpoch_ms','MaxIncludingInit_ms','DeadlineMissesIncludingInit'});
                atomic_table(prefix+"_epochs.csv",samples);
                atomic_table(prefix+"_summary.csv",row);
                fprintf('%s %s repeat %d | P99 %.3f ms | max %.3f ms | %d misses\n', ...
                    id,mode,trial,row.P99_ms,row.Max_ms,row.DeadlineMisses);
            end
            order = fliplr(order);
        end
    end
end
end

function validate_tape(tape)
assert(isfield(tape,'initialState') && isequaln(tape.initialState,eskf('init',tape.params)), ...
    'Holdout:Prior','The tape prior disagrees with the frozen ESKF initializer.');
assert(tape.maxAge==.70 && numel(tape.packets)==4001 && numel(tape.events)==4001);
for k=1:numel(tape.packets)
    packet = tape.packets{k};
    assert(packet.tick==(k-1)*tape.params.period.imu && ...
        abs(packet.time-packet.tick*tape.params.dt)<=eps(max(1,packet.time)) && ...
        isequal(size(packet.imu),[6,1]) && all(isfinite(packet.imu)));
    for event = reshape(tape.events{k},1,[])
        assert(event.acquisitionTick<=event.arrivalTick && event.arrivalTick==packet.tick && ...
            all(isfinite(event.value)) && all(isfinite(event.R),'all'));
    end
end
end

function [history,samples,init] = traverse(tape,mode,timed)
params = tape.params;
n = numel(tape.packets);
posterior = zeros(241,n);
adapted = zeros(18,n);
events = cell(n,1);
counters = zeros(n,6);
rows = zeros(n,6);
if timed, clock = tic; end
ctx = replay('init',params,char(mode),tape.maxAge);
init = NaN;
if timed, init = 1000*toc(clock); end
for k=1:n
    packet = tape.packets{k};
    incoming = tape.events{k};
    if timed, clock = tic; end
    [ctx,state,diag] = replay('step',ctx,packet,incoming,params);
    adapter = stage_c_adapter(state,packet.imu);
    if timed
        elapsed = toc(clock);
        rows(k,:) = [packet.tick,packet.time,1000*elapsed,1000*diag.replaySeconds, ...
            diag.replayedSteps,diag.bufferBytes];
    end
    posterior(:,k) = [state.p;state.v;state.q;state.ba;state.bg;state.P(:)];
    adapted(:,k) = adapter;
    events{k} = diag.events;
    counters(k,:) = [diag.accepted,diag.duplicates,diag.old,diag.invalid, ...
        diag.replayedSteps,diag.bufferEpochs];
end
history = struct('posterior',posterior,'adapted',adapted,'events',{events},'counters',counters);
samples = array2table(rows,'VariableNames', ...
    {'Tick','Time_s','Navigation_ms','Replay_ms','ReplayedSteps','LogicalBytes'});
end

function validate_record(prefix,seed,profile,mode,trial,n)
row = readtable(prefix+"_summary.csv",'TextType','string');
samples = readtable(prefix+"_epochs.csv");
assert(height(row)==1 && row.Seed==seed && row.Profile==profile && row.Mode==mode && ...
    row.Repetition==trial && row.Epochs==n && logical(row.ExactReferenceMatch) && ...
    height(samples)==n && all(isfinite(samples.Navigation_ms)), ...
    'Holdout:SerialRecord','Inconsistent resumed serial timing record.');
end

function atomic_table(path,data)
temporary = path+".partial.csv";
writetable(data,temporary);
[ok,message] = movefile(temporary,path);
assert(ok,'Holdout:SerialWrite','%s',message);
end

function atomic_reference(path,reference)
temporary = path+".partial.mat";
save(temporary,'reference','-v7');
[ok,message] = movefile(temporary,path);
assert(ok,'Holdout:SerialWrite','%s',message);
end
