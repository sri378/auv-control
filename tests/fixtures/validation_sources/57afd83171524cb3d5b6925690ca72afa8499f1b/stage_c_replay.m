function varargout = stage_c_replay(action,varargin)
% Stage C navigation with bounded acquisition-time replay or arrival-time aiding.
% ctx = stage_c_replay('init',p,mode,maxAge_s)
% [ctx,s,diag] = stage_c_replay('step',ctx,packet,events,p)
% Optional step mode: 'lean' skips byte measurement and returns zero bytes.
% The 'profile' mode times sections of acquisition-time replay.
% The default preserves the frozen algorithm and byte instrumentation.
% The IMU packet starts at tick zero and advances by p.period.imu. The sample
% at each subsequent tick drives the preceding interval. Aiding timestamps
% must use the same clock and lie on the IMU grid. One physical observation
% per stream per acquisition epoch is supported. Both modes reject aids
% outside the configured age window, which also bounds duplicate tracking.
% Use the same navigation parameters p throughout a filter run.
switch action
    case 'init'
        varargout{1} = initialize(varargin{:});
    case 'step'
        [varargout{1:nargout}] = advance(varargin{:});
    otherwise
        error('stage_c_replay:Action','Unknown replay action %s.',action);
end
end

function ctx = initialize(p,mode,maxAge_s)
assert(any(strcmp(mode,{'arrival','replay'})), ...
    'stage_c_replay:Mode','Choose arrival or replay aiding.');
validateattributes(p.dt,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(p.period.imu,{'numeric'},{'scalar','real','finite','integer','positive'});
validateattributes(maxAge_s,{'numeric'},{'scalar','real','finite','nonnegative'});
ctx.replay = strcmp(mode,'replay');
ctx.dt = double(p.dt);
ctx.stride = double(p.period.imu);
ctx.interval = ctx.dt*ctx.stride;
ageEpochs = double(maxAge_s)/ctx.interval;
ctx.capacity = floor(ageEpochs+8*eps(max(1,ageEpochs)))+1;
ctx.tick = -ctx.stride;
ctx.ids = zeros(3,ctx.capacity,'uint64');
ctx.seen = false(3,ctx.capacity);
s = stage_c_eskf('init',p);
if ctx.replay
    ctx.anchor = s;
    ctx.post = cell(1,ctx.capacity);
    ctx.imu = zeros(6,ctx.capacity);
    ctx.events = cell(3,ctx.capacity);
else
    ctx.state = s;
end
end

function [ctx,s,info] = advance(ctx,packet,events,p,mode)
if nargin < 5, mode = 'frozen'; end
switch mode
    case 'frozen'
        profile = false;
        measureBytes = true;
    case {'lean','profile'}
        profile = strcmp(mode,'profile');
        measureBytes = profile;
    otherwise
        error('stage_c_replay:StepMode','Unknown replay step mode.');
end
if profile, clock = tic; end
assert(valid_clock(packet.tick,packet.time,ctx) && packet.tick == ctx.tick+ctx.stride && ...
    isnumeric(packet.imu) && isreal(packet.imu) && isequal(size(packet.imu),[6,1]) && ...
    all(isfinite(packet.imu)), ...
    'stage_c_replay:IMU','Expected a finite IMU sample at the next epoch.');
ctx.tick = double(packet.tick);
epoch = ctx.tick/ctx.stride;
slot = mod(epoch,ctx.capacity)+1;
oldest = max(0,epoch-ctx.capacity+1);
ctx.seen(:,slot) = false;
if ctx.replay
    if epoch >= ctx.capacity
        % Preserve the posterior just before the new oldest epoch.
        ctx.anchor = ctx.post{slot};
    end
    ctx.events(:,slot) = {[]};
    ctx.imu(:,slot) = packet.imu;
end

logged = struct('sensor',{},'value',{},'R',{},'id',{},'acquisitionTick',{}, ...
    'acquisitionTime',{},'arrivalTick',{},'arrivalTime',{},'processingTick',{}, ...
    'processingTime',{},'innovation',{});
info = struct('accepted',0,'duplicates',0,'old',0,'invalid',0,'replayedSteps',0, ...
    'replaySeconds',0,'events',logged,'bufferEpochs',epoch-oldest+1,'bufferBytes',0);
if profile
    % Seconds accumulated by validation/ring advance, admission, propagation,
    % aiding update, replay history traversal, event output, and size lookup.
    info.sections = zeros(1,7);
    info.sections(1) = toc(clock);
    clock = tic;
end
[ctx,accepted,info] = ingest(ctx,events,oldest,info);
if profile, info.sections(2) = toc(clock); end
if ctx.replay
    [ctx,s,info] = rebuild(ctx,p,epoch,oldest,accepted,info,profile);
else
    s = ctx.state;
    if epoch > 0
        s = stage_c_eskf('predict',s,packet.imu,ctx.interval,p);
    end
    for j = 1:numel(accepted)
        [s,innovation] = stage_c_eskf('update',s,accepted(j));
        info.events(end+1) = logged_event(accepted(j),ctx.tick,double(packet.time),innovation);
    end
    ctx.state = s;
end
if measureBytes
    if profile, clock = tic; end
    memory = whos('ctx');
    info.bufferBytes = memory.bytes;
    if profile, info.sections(7) = toc(clock); end
end
end

function [ctx,accepted,info] = ingest(ctx,events,oldest,info)
template = struct('sensor','','value',[],'R',[],'id',uint64(0),'acquisitionTick',0, ...
    'acquisitionTime',0,'arrivalTick',0,'arrivalTime',0);
accepted = repmat(template,1,0);
if isempty(events), return; end
if ~isstruct(events) || ~all(isfield(events,fieldnames(template)))
    info.invalid = numel(events);
    return
end
sensors = {'dvl','depth','usbl'};
dimension = [3,1,3];
candidates = repmat(template,1,numel(events));
keys = zeros(numel(events),3,'uint64');
count = 0;
for j = 1:numel(events)
    event = events(j);
    sensor = find(strcmp(event.sensor,sensors),1);
    if isempty(sensor) || ~valid_clock(event.acquisitionTick,event.acquisitionTime,ctx) || ...
            ~valid_clock(event.arrivalTick,event.arrivalTime,ctx) || ...
            event.arrivalTick < event.acquisitionTick || event.arrivalTick > ctx.tick || ...
            ~valid_id(event.id)
        info.invalid = info.invalid+1;
        continue
    end
    acquisitionEpoch = double(event.acquisitionTick)/ctx.stride;
    if acquisitionEpoch < oldest
        info.old = info.old+1;
        continue
    end
    [valid,R] = valid_measurement(event,dimension(sensor));
    if ~valid
        info.invalid = info.invalid+1;
        continue
    end
    count = count+1;
    keys(count,:) = [uint64(acquisitionEpoch),uint64(sensor),uint64(event.id)];
    candidates(count) = struct('sensor',sensors{sensor},'value',double(event.value(:)), ...
        'R',R,'id',uint64(event.id),'acquisitionTick',double(event.acquisitionTick), ...
        'acquisitionTime',double(event.acquisitionTime),'arrivalTick',double(event.arrivalTick), ...
        'arrivalTime',double(event.arrivalTime));
end

% Stable chronological ordering is independent of envelope order.
[~,order] = sortrows(keys(1:count,:));
for j = 1:count
    k = order(j);
    event = candidates(k);
    sensor = double(keys(k,2));
    slot = mod(double(keys(k,1)),ctx.capacity)+1;
    if any(ctx.seen & ctx.ids == event.id,'all')
        info.duplicates = info.duplicates+1;
    elseif ctx.seen(sensor,slot)
        info.invalid = info.invalid+1;
    else
        ctx.ids(sensor,slot) = event.id;
        ctx.seen(sensor,slot) = true;
        if ctx.replay, ctx.events{sensor,slot} = event; end
        accepted(end+1) = event; %#ok<AGROW> Bounded by sensors times retained epochs.
    end
end
info.accepted = numel(accepted);
end

function [ctx,s,info] = rebuild(ctx,p,epoch,oldest,accepted,info,profile)
if profile, clock = tic; end
first = epoch;
if ~isempty(accepted), first = accepted(1).acquisitionTick/ctx.stride; end
info.replayedSteps = epoch-first;
if info.replayedSteps > 0, started = tic; end
if first == oldest
    s = ctx.anchor;
else
    preceding = mod(first-1,ctx.capacity)+1;
    s = ctx.post{preceding};
end
newIds = [accepted.id];
if profile
    historySetup = toc(clock);
    rebuildClock = tic;
end
for j = first:epoch
    slot = mod(j,ctx.capacity)+1;
    if j > 0
        if profile, clock = tic; end
        s = stage_c_eskf('predict',s,ctx.imu(:,slot),ctx.interval,p);
        if profile, info.sections(3) = info.sections(3) + toc(clock); end
    end
    for sensor = 1:3
        event = ctx.events{sensor,slot};
        if isempty(event), continue; end
        if profile, clock = tic; end
        [s,innovation] = stage_c_eskf('update',s,event);
        if profile, info.sections(4) = info.sections(4) + toc(clock); end
        if any(event.id == newIds)
            if profile, clock = tic; end
            info.events(end+1) = logged_event(event,event.acquisitionTick, ...
                event.acquisitionTime,innovation);
            if profile, info.sections(6) = info.sections(6) + toc(clock); end
        end
    end
    ctx.post{slot} = s;
end
if info.replayedSteps > 0, info.replaySeconds = toc(started); end
if profile
    info.sections(5) = historySetup + toc(rebuildClock) - sum(info.sections([3,4,6]));
end
end

function out = logged_event(event,tick,time,innovation)
out = event;
out.processingTick = tick;
out.processingTime = time;
out.innovation = innovation;
end

function result = valid_clock(tick,time,ctx)
result = isnumeric(tick) && isreal(tick) && isscalar(tick) && isfinite(tick) && ...
    tick >= 0 && tick <= flintmax && mod(double(tick),ctx.stride) == 0 && ...
    isnumeric(time) && isreal(time) && isscalar(time) && isfinite(time) && ...
    abs(double(time)-double(tick)*ctx.dt) <= 8*eps(max(1,abs(double(time))));
end

function result = valid_id(id)
result = isnumeric(id) && isscalar(id) && isreal(id) && isfinite(id) && id >= 0 && ...
    (isinteger(id) || (id <= flintmax && id == fix(id)));
end

function [result,R] = valid_measurement(event,dimension)
R = event.R;
result = isnumeric(event.value) && isreal(event.value) && isvector(event.value) && ...
    numel(event.value) == dimension && all(isfinite(event.value),'all') && ...
    isnumeric(R) && isreal(R) && isequal(size(R),[dimension,dimension]) && ...
    all(isfinite(R),'all');
if ~result, return; end
R = double(R);
result = norm(R-R','fro') <= 16*eps(norm(R,'fro'));
if ~result, return; end
R = (R+R')/2;
[~,flag] = chol(R);
result = flag == 0;
end
