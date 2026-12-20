function effort_timing_profile(kind,seed,profile,mode,hostStartMs)
% Benchmarks the same acquisition and delivery stream through all replay modes.
% Invoke from a fresh single-threaded MATLAB process for each cold comparison.
arguments
    kind (1,1) string {mustBeMember(kind,["serial","cold"])}
    seed (1,1) double {mustBeMember(seed,8501:8506)} = 8501
    profile (1,1) string {mustBeMember(profile,["Matched","Transport"])} = "Transport"
    mode (1,1) string {mustBeMember(mode,["frozen","lean"])} = "frozen"
    hostStartMs (1,1) double = NaN
end
launch_ms = 1000*posixtime(datetime('now','TimeZone','UTC'))-hostStartMs;
root = fullfile("results","effort_timing");
out = fullfile(root,"timing");
if ~isfolder(out), mkdir(out); end
if kind=="cold"
    loadClock = tic;
    tape = load_tape(root,seed,profile);
    load_ms = 1000*toc(loadClock);
    [sample,~,setup_ms,bytes] = process_tape(tape,mode);
    record(out,kind,seed,profile,mode,1,sample,setup_ms,bytes,load_ms,NaN,launch_ms);
    return
end

% A complete untimed tape warms both the MATLAB code and the linear algebra.
tape = load_tape(root,seed,"Transport");
process_tape(tape,"frozen");
process_tape(tape,"lean");
process_tape(tape,"profile");
modes = ["frozen","lean","profile"];
for p = ["Matched","Transport"]
    for s = 8501:8506
        tape = load_tape(root,s,p);
        [~,ref] = process_tape(tape,"frozen");
        for cycle=1:2
            order = modes;
            if mod(s+cycle,2)==0, order=fliplr(order); end
            for option = order
                [sample,actual,setup_ms,bytes] = process_tape(tape,option);
                assert(isequaln(ref,actual),'AUV:ReplayEquivalence', ...
                    'State, covariance or innovations differ for %d %s %s.',s,p,option);
                record(out,kind,s,p,option,cycle,sample,setup_ms,bytes,NaN,0,NaN);
            end
        end
    end
end
end

function tape = load_tape(root,seed,profile)
data = load(fullfile(root,"tapes",compose("%d_%s_Fixed20.mat",seed,profile)),'tape');
tape = data.tape;
end

function [sample,history,setup_ms,bytes] = process_tape(tape,mode)
params = tape.params;
count = numel(tape.packets);
estimate = zeros(count,1);
replay = zeros(count,1);
steps = zeros(count,1);
logging = zeros(count,1);
sections = nan(count,7);
history = cell(count,3);
replayStep = @stage_c_replay;
options = {char(mode)};
if mode=="frozen"
    assert(exist('stage_c_replay_frozen','file')==2,'Put the replay reference from 4975757 on the MATLAB path.');
    replayStep = @stage_c_replay_frozen;
    options = {};
end
clock = tic;
ctx = replayStep('init',params,'replay',tape.maxAge);
setup_ms = 1000*toc(clock);
peak = 0;
for k=1:count
    packet = tape.packets{k};
    events = tape.events{k};
    clock = tic;
    [ctx,state,diag] = replayStep('step',ctx,packet,events,params,options{:});
    adapter = stage_c_adapter(state,packet.imu);
    estimate(k) = toc(clock);

    % Observe and retain outputs after the same timed boundary as Stage C.
    clock = tic;
    replay(k) = diag.replaySeconds;
    steps(k) = diag.replayedSteps;
    peak = max(peak,diag.bufferBytes);
    history{k,1} = [state.p;state.v;state.q;state.ba;state.bg;state.P(:);adapter];
    history{k,2} = diag.events;
    history{k,3} = [diag.accepted,diag.duplicates,diag.old,diag.invalid,diag.replayedSteps,diag.bufferEpochs];
    if isfield(diag,'sections'), sections(k,:) = diag.sections; end
    logging(k) = toc(clock);
end
memory = whos('ctx');
bytes = max(peak,memory.bytes);
time = cellfun(@(p) double(p.time),tape.packets)';
sample = array2table([time,1000*estimate,1000*replay,steps,1000*logging,1000*sections], ...
    'VariableNames',{'Time_s','Estimator_ms','Replay_ms','ReplayedSteps','OutputLog_ms', ...
    'InputRing_ms','Admission_ms','Propagate_ms','Update_ms','HistoryLoop_ms', ...
    'EventLog_ms','Whos_ms'});
end

function record(out,kind,seed,profile,mode,trial,sample,setup_ms,bytes,load_ms,maxDelta,launch_ms)
name = compose("%s_%d_%s_%s_%d",kind,seed,profile,mode,trial);
epochs = fullfile(out,name+".csv");
writetable(sample,epochs);
t = sort(sample.Estimator_ms);
late = t > 10;
replay = sample.Replay_ms(sample.ReplayedSteps>0);
row = table(kind,seed,profile,mode,trial,height(sample),setup_ms,load_ms,launch_ms, ...
    sample.Estimator_ms(1),mean(t),t(ceil(.95*numel(t))),t(ceil(.99*numel(t))), ...
    max(t),sum(late),sum(sample.Estimator_ms(2:end)>10),bytes,mean(replay), ...
    max([0;replay]),maxDelta,'VariableNames', ...
    {'Kind','Seed','Profile','Mode','Trial','Epochs','FilterInit_ms','TapeLoad_ms','HostLaunchToBatch_ms', ...
    'FirstEpoch_ms','Mean_ms','P95_ms','P99_ms','Max_ms','DeadlineMisses', ...
    'MissesAfterFirst','LogicalBytes','MeanReplay_ms','MaxReplay_ms','ExactHistoryMaxDelta'});
writetable(row,fullfile(out,name+"_summary.csv"));
fprintf('%s | p99 %.3f ms | max %.3f ms | misses %d\n',name,row.P99_ms,row.Max_ms,row.DeadlineMisses);
end
