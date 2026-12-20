function [packet,q,age,events] = stage_c_transport(packet,q,p,m,seed,n,outages)
if nargin < 7, outages = zeros(0,3); end
if isempty(q), q = initialize(p,m,seed,outages); end
assert(packet.tick == q.nextTick && packet.tick <= n && ...
    abs(packet.time-packet.tick*p.dt) <= 8*eps(max(1,abs(packet.time))), ...
    'stage_c_transport:Clock','Transport requires the acquisition packet at each IMU epoch.');

% Preserve plant-tick random draws
draws = rand(q.stream,3,packet.tick-q.lastDrawTick);
kept = draws(:,end) >= q.loss;
q.lastDrawTick = packet.tick;
q.nextTick = packet.tick+p.period.imu;
epoch = packet.tick/p.period.imu;
inside = packet.time >= q.outages(:,1) & packet.time < q.outages(:,2);
age = -ones(3,1);
events = struct('sensor',{},'value',{},'R',{},'id',{},'acquisitionTick',{}, ...
    'acquisitionTime',{},'arrivalTick',{},'arrivalTime',{});
for j = 1:3
    sensor = q.sensors{j};
    queue = q.pending{j};
    outage = any(inside & (q.outages(:,3) == 0 | q.outages(:,3) == j));
    if ~isempty(packet.(sensor)) && kept(j) && ~outage
        destination = mod(epoch+q.delayEpochs(j),numel(queue))+1;
        queue{destination} = struct('sensor',sensor,'value',packet.(sensor), ...
            'R',q.covariance{j},'id',3*uint64(packet.tick)+uint64(j), ...
            'acquisitionTick',packet.tick,'acquisitionTime',packet.time, ...
            'arrivalTick',[],'arrivalTime',[]);
    end
    packet.(sensor) = [];
    source = mod(epoch,numel(queue))+1;
    event = queue{source};
    if ~isempty(event)
        event.arrivalTick = packet.tick;
        event.arrivalTime = packet.time;
        events(end+1) = event; %#ok<AGROW>
        packet.(sensor) = event.value;
        age(j) = (packet.tick-event.acquisitionTick)*p.dt;
        queue{source} = [];
    end
    q.pending{j} = queue;
end
end

function q = initialize(p,m,seed,outages)
if isempty(m)
    m = struct('delay_s',zeros(1,3),'loss',zeros(1,3));
end
if isempty(outages), outages = zeros(0,3); end
if size(outages,2) == 2, outages(:,3) = 0; end
assert(size(outages,2) == 3 && all(isfinite(outages),'all') && ...
    all(outages(:,1) >= 0 & outages(:,2) > outages(:,1)) && ...
    all(ismember(outages(:,3),0:3)), ...
    'stage_c_transport:Outages','Outages require [start,end] or [start,end,sensor code] rows.');
interval = p.dt*p.period.imu;
delayEpochs = round(m.delay_s(:)/interval);
assert(numel(delayEpochs) == 3 && all(delayEpochs >= 0) && ...
    all(abs(delayEpochs*interval-m.delay_s(:)) < 1e-12) && ...
    numel(m.loss) == 3 && all(m.loss(:) >= 0 & m.loss(:) <= 1), ...
    'stage_c_transport:Schedule','Aiding delays must be nonnegative multiples of the IMU interval.');
q.sensors = {'dvl','depth','usbl'};
q.covariance = {eye(3)*p.sensor.dvl^2,p.sensor.depth^2,diag(p.sensor.usbl(:).^2)};
q.pending = arrayfun(@(d) cell(1,d+1),delayEpochs,'UniformOutput',false);
q.delayEpochs = delayEpochs;
q.loss = m.loss(:);
q.outages = outages;
q.stream = RandStream('mt19937ar','Seed',mod(seed+1198237,2^32));
q.nextTick = 0;
q.lastDrawTick = -1;
end
