function stage_c_validation(root)
% Independent deterministic C1/C2 tests. No plant truth, full config or seeds.
% Numerical reference rotations use matrix exponentials/logarithms; replay
% references rebuild from time zero and never read the production buffer.
if nargin, addpath(root); end
passed = 0;
check(@analytic_motion,'C1 stationary, velocity, rotation and combined analytic motion');
check(@coordinates,'C1 independent rotation, adapter and quaternion checks');
check(@transition_jacobian,'C1 finite-difference discrete state transition');
check(@measurement_jacobians,'C1 finite-difference aiding Jacobians');
check(@linear_posterior,'C1 independent information-form aiding posterior');
check(@reset_jacobian,'C1 finite-difference attitude covariance reset');
check(@process_noise,'C1 independent sampled-noise map and bias random walk');
check(@outage_recovery,'C1 positive covariance through outage and recovery');
check(@chronological_replay,'C2 chronological cutoff oracle, disorder and duplicates');
check(@zero_delay,'C2 zero-delay arrival/replay equivalence');
check(@actuator_independence,'C1/C2 complete packet-stream wrench independence');
check(@bounded_replay,'C2 bounded history, old/invalid rejection and repeated replay');
check(@transport_pairing,'C2 legacy paired transport, acquisition stamps and outages');
fprintf('PASS | %d Stage C validation groups.\n',passed);
    function check(test,name)
        try
            test();
            fprintf('  PASS %s\n',name);
            passed = passed+1;
        catch failure
            fprintf(2,'  FAIL %s | %s\n',name,failure.message);
            rethrow(failure)
        end
    end
end

function p = parameters
% Calibration-only synthetic inputs: intentionally independent of config.m.
p.dt = .01;
p.period.imu = 2;
p.gravity = 9.81;
p.imuStd = [.03;.025;.04;.002;.003;.0025];
p.biasWalkStd = [.001;.002;.0015;.0001;.0002;.00015];
p.initial = zeros(18,1);
p.initialStd = [.3*ones(3,1);.04*ones(3,1);.2*ones(3,1); ...
    .01*ones(3,1);.02*ones(3,1);.003*ones(3,1)];
p.sensor = struct('dvl',.04,'depth',.08,'usbl',[.2;.25;.3]);
end

function s = rich_state(p)
p.initial(1:9) = [.3;-.8;1.2;.21;-.32;.43;.4;-.2;.15];
p.initial(13:18) = [.01;-.02;.03;.002;-.001;.003];
s = stage_c_eskf('init',p);
% Nontrivial correlations make measurement injection/reset observable.
A = reshape(sin(1:225),15,15)/100;
s.P = s.P+A*A';
end

function analytic_motion
p = parameters;
s = stage_c_eskf('init',p);
for k = 1:200
    s = stage_c_eskf('predict',s,[0;0;-p.gravity;0;0;0],.01,p);
end
near([s.p;s.v;s.q],[zeros(6,1);1;0;0;0],1e-13,'Stationary gravity cancellation');
s.v = [.7;-.3;.2]; v = s.v;
for k = 1:100
    s = stage_c_eskf('predict',s,[0;0;-p.gravity;0;0;0],.02,p);
end
near(s.p,2*v,1e-13,'Constant NED velocity');
% Rotation about an arbitrary body axis: gravity samples cancel at midpoint.
s = stage_c_eskf('init',p); omega = [.12;-.17;.23]; h = .01;
for k = 1:300
    Rmid = expm(hat(omega)*((k-.5)*h));
    imu = [Rmid'*[0;0;-p.gravity];omega];
    s = stage_c_eskf('predict',s,imu,h,p);
end
near(stage_c_eskf('rotation',s.q),expm(hat(omega)*3),2e-13,'Constant angular rate');
near([s.p;s.v],zeros(6,1),5e-12,'Rotating gravity cancellation');
assert(abs(norm(s.q)-1)<4*eps,'Quaternion lost unit norm.');
% Body-fixed horizontal acceleration under constant yaw has closed form.
errors = zeros(1,2);
for j = 1:2
    h = .01/2^(j-1); s = stage_c_eskf('init',p);
    a = .4; b = -.1; w = .7; T = 2;
    for k = 1:round(T/h)
        s = stage_c_eskf('predict',s,[a;b;-p.gravity;0;0;w],h,p);
    end
    exactV = [a*sin(w*T)/w+b*(cos(w*T)-1)/w; ...
        a*(1-cos(w*T))/w+b*sin(w*T)/w;0];
    exactP = [a*(1-cos(w*T))/w^2+b*(sin(w*T)/w^2-T/w); ...
        a*(T/w-sin(w*T)/w^2)+b*(1-cos(w*T))/w^2;0];
    errors(j) = norm([s.p-exactP;s.v-exactV]);
end
assert(errors(2)<1e-5 && errors(1)/errors(2)>3.9, ...
    'Combined-motion midpoint accuracy/order failed.');
end

function coordinates
p = parameters; s = rich_state(p); a = p.initial;
% Known individual 90-degree rotations fix Hamilton signs and frame direction.
axes = eye(3);
for k = 1:3
    q = [cos(pi/4);sin(pi/4)*axes(:,k)];
    near(stage_c_eskf('rotation',q),expm(hat(axes(:,k))*pi/2),1e-14,'Body-to-NED axes');
end
[x,R] = stage_c_adapter(s,[.1;.2;.3;.11;-.12;.13]);
near(R'*R,eye(3),1e-14,'Rotation orthogonality');
near(det(R),1,1e-14,'Rotation handedness');
near(x(1:3),s.p,0,'Adapter position');
near(R*x(7:9),s.v,1e-14,'Adapter body velocity');
near(x(10:12),[.11;-.12;.13]-s.bg,0,'Adapter bias-corrected rate');
RfromEuler = expm(hat([0;0;x(6)]))*expm(hat([0;x(5);0]))*expm(hat([x(4);0;0]));
near(RfromEuler,R,1e-14,'Adapter Euler convention');
assert(numel(x)==18 && numel(a)==18);
end

function transition_jacobian
p = parameters; s = rich_state(p);
imu = [.8;-.4;-9.4;.2;-.3;.15]; dt = .037;
[nominal,F] = stage_c_eskf('predict',s,imu,dt,p);
numeric = zeros(15); h = 2e-6;
for k = 1:15
    e = zeros(15,1); e(k) = h;
    plus = stage_c_eskf('predict',retract(s,e),imu,dt,p);
    minus = stage_c_eskf('predict',retract(s,-e),imu,dt,p);
    numeric(:,k) = (local_error(nominal,plus)-local_error(nominal,minus))/(2*h);
end
near(F,numeric,3e-8,'Discrete transition finite differences');
end

function measurement_jacobians
p = parameters; s = rich_state(p); sensors = {'dvl','depth','usbl'};
for j = 1:3
    z = observation(s,sensors{j});
    event = struct('sensor',sensors{j},'value',z,'R',eye(numel(z))*.1);
    [~,~,H] = stage_c_eskf('update',s,event);
    numerical = zeros(numel(z),15); h = 2e-6;
    for k = 1:15
        e = zeros(15,1); e(k) = h;
        numerical(:,k) = (observation(retract(s,e),sensors{j})- ...
            observation(retract(s,-e),sensors{j}))/(2*h);
    end
    near(H,numerical,2e-9,[sensors{j},' observation finite differences']);
end
end

function reset_jacobian
p = parameters; s = rich_state(p);
event = struct('sensor','dvl','value',[.9;-.7;.4],'R',.003*eye(3));
[corrected,~,~,G] = stage_c_eskf('update',s,event);
d = rotation_vector(stage_c_eskf('rotation',s.q)'*stage_c_eskf('rotation',corrected.q));
numeric = zeros(3); h = 2e-6;
for j = 1:3
    e = zeros(3,1); e(j) = h;
    plus = rotation_vector(expm(-hat(d))*expm(hat(d+e)));
    minus = rotation_vector(expm(-hat(d))*expm(hat(d-e)));
    numeric(:,j) = (plus-minus)/(2*h);
end
near(G(7:9,7:9),numeric,2e-9,'Attitude reset finite differences');
assert(norm(d)>1e-3,'Reset test failed to excite an attitude correction.');
end

function linear_posterior
% Linear position aiding has an exact Gaussian posterior in information form.
p = parameters; s = stage_c_eskf('init',p);
s.p = [.4;-.7;.2];
event = struct('sensor','usbl','value',[-.2;.1;.3], ...
    'R',[.08,.01,0;.01,.06,.005;0,.005,.09]);
H = [eye(3),zeros(3,12)];
precision = (s.P\eye(15))+H'*(event.R\H);
expectedP = precision\eye(15);
expectedDelta = precision\(H'*(event.R\(event.value-s.p)));
actual = stage_c_eskf('update',s,event);
near(actual.P,expectedP,2e-15,'Information-form covariance reference');
near(local_error(s,actual),expectedDelta,2e-15,'Information-form posterior mean reference');
end

function process_noise
p = parameters; s = rich_state(p); imu = [.7;-.3;-9.2;.3;-.2;.1]; dt = .027;
[nominal,~,Q] = stage_c_eskf('predict',s,imu,dt,p);
Jimu = zeros(15,6); Jwalk = zeros(15,6); h = 2e-6;
for k = 1:6
    e = zeros(6,1); e(k) = h;
    plus = stage_c_eskf('predict',s,imu+e,dt,p);
    minus = stage_c_eskf('predict',s,imu-e,dt,p);
    Jimu(:,k) = (local_error(nominal,plus)-local_error(nominal,minus))/(2*h);
    b = zeros(15,1); b(k+9) = h;
    plus = stage_c_eskf('predict',retract(s,b),imu,dt,p);
    minus = stage_c_eskf('predict',retract(s,-b),imu,dt,p);
    Jwalk(:,k) = (local_error(nominal,plus)-local_error(nominal,minus))/(2*h);
end
expected = Jimu*diag(p.imuStd.^2)*Jimu'+Jwalk*diag(dt*p.biasWalkStd.^2)*Jwalk';
near(Q,expected,1e-12,'Independent discrete noise map');
initialBiasP = s.P(10:15,10:15);
initialBias = [s.ba;s.bg];
for k = 1:80
    s = stage_c_eskf('predict',s,imu,dt,p);
end
near(s.P(10:15,10:15),initialBiasP+80*dt*diag(p.biasWalkStd.^2), ...
    2e-15,'Bias random-walk covariance accumulation');
near([s.ba;s.bg],initialBias,0,'Zero-mean bias walk leaves nominal bias unchanged');
end

function outage_recovery
p = parameters; s = stage_c_eskf('init',p);
s.p = [1;-.5;.7]; s.v = [.12;-.08;.04];
initialError = norm(s.p);
for k = 1:350
    s = stage_c_eskf('predict',s,[0;0;-p.gravity;0;0;0],.02,p);
    if k>150
        s = stage_c_eskf('update',s,struct('sensor','usbl','value',zeros(3,1),'R',.01*eye(3)));
        s = stage_c_eskf('update',s,struct('sensor','dvl','value',zeros(3,1),'R',.001*eye(3)));
    end
    assert_spd(s.P);
end
assert(norm(s.p)<.03*initialError,'Aiding recovery did not reduce position error.');
assert(abs(norm(s.q)-1)<4*eps);
end

function chronological_replay
p = parameters; N = 42; allEvents = event_schedule(p,N);
ctx = stage_c_replay('init',p,'replay',2);
reordered = stage_c_replay('init',p,'replay',2);
for epoch = 0:N
    packet = imu_packet(epoch,p);
    incoming = allEvents([allEvents.arrivalTick]==packet.tick);
    [ctx,s,info] = stage_c_replay('step',ctx,packet,incoming,p);
    [reordered,t] = stage_c_replay('step',reordered,packet,incoming(end:-1:1),p);
    reference = chronological_oracle(p,epoch,allEvents([allEvents.arrivalTick]<=packet.tick));
    state_near(s,reference,3e-12,'Replay versus cutoff chronological oracle');
    state_near(s,t,0,'Simultaneous delivery order invariance');
    assert(info.accepted==numel(incoming));
    if epoch==17
        % Re-delivery is tested at the next epoch, preserving IMU chronology.
        duplicate = allEvents(find([allEvents.arrivalTick]<=packet.tick,1,'last'));
    end
    if epoch==18
        % A separate context proves rejecting duplicates leaves posterior intact.
        twin = ctx;
    elseif epoch==19
        [twin,u,duplicateInfo] = stage_c_replay('step',twin,packet,[incoming,duplicate],p);
        state_near(s,u,0,'Duplicate leaves present estimate unchanged');
        assert(duplicateInfo.duplicates==1);
    end
end
end

function zero_delay
p = parameters; a = stage_c_replay('init',p,'arrival',1);
b = stage_c_replay('init',p,'replay',1); allEvents = event_schedule(p,35);
for k = 1:numel(allEvents)
    allEvents(k).arrivalTick = allEvents(k).acquisitionTick;
    allEvents(k).arrivalTime = allEvents(k).acquisitionTime;
end
for epoch = 0:35
    packet = imu_packet(epoch,p); events = allEvents([allEvents.arrivalTick]==packet.tick);
    [a,s] = stage_c_replay('step',a,packet,events,p);
    [b,t] = stage_c_replay('step',b,packet,events,p);
    state_near(s,t,0,'Zero-delay replay/arrival equivalence');
end
end

function actuator_independence
p = parameters; allEvents = event_schedule(p,28);
for mode = {'arrival','replay'}
    a = stage_c_replay('init',p,mode{1},1); b = a;
    for epoch = 0:28
        packet = imu_packet(epoch,p); changed = packet;
        packet.nominalWrench = zeros(6,1); packet.predictedWrench = zeros(6,1);
        packet.tauNominal = zeros(6,1);
        changed.nominalWrench = 1e6*cos((1:6)'+epoch);
        changed.predictedWrench = -changed.nominalWrench;
        changed.tauNominal = 3*changed.nominalWrench;
        events = allEvents([allEvents.arrivalTick]==packet.tick);
        [a,s] = stage_c_replay('step',a,packet,events,p);
        [b,t] = stage_c_replay('step',b,changed,events,p);
        state_near(s,t,0,'Changed actuator predictions affected navigation');
    end
end
end

function bounded_replay
p = parameters; maxAge = .14; ctx = stage_c_replay('init',p,'replay',maxAge);
capacity = round(maxAge/(p.dt*p.period.imu))+1;
maxBytes = 0; earlyBytes = 0;
for epoch = 0:240
    packet = imu_packet(epoch,p); events = empty_events;
    if epoch>=5
        events = event_at('usbl',epoch-5,epoch,1000+epoch,p);
    end
    if epoch==70
        old = event_at('depth',epoch-capacity,epoch,90001,p);
        future = event_at('depth',epoch+1,epoch+1,90002,p);
        offgrid = event_at('depth',epoch,epoch,90003,p);
        offgrid.acquisitionTick = offgrid.acquisitionTick+1;
        offgrid.acquisitionTime = offgrid.acquisitionTick*p.dt;
        events = [events,old,future,offgrid];
    end
    [ctx,s,info] = stage_c_replay('step',ctx,packet,events,p);
    assert_spd(s.P);
    assert(info.bufferEpochs<=capacity && info.replayedSteps<=capacity-1);
    assert(numel(ctx.post)==capacity && size(ctx.imu,2)==capacity && numel(ctx.events)==3*capacity);
    if epoch==70, assert(info.old==1 && info.invalid==2 && info.accepted==1); end
    if epoch==40, earlyBytes = info.bufferBytes; end
    if epoch>40, maxBytes = max(maxBytes,info.bufferBytes); end
end
assert(maxBytes<=1.1*earlyBytes,'Replay storage grew with elapsed run length.');
fprintf('    replay buffer: %d epochs, maximum %.1f KiB\n',capacity,maxBytes/1024);
end

function transport_pairing
p = parameters; seed = 1701; N = 100; n = N*p.period.imu;
m = struct('delay_s',[.04,.06,.08],'loss',[.2,.35,.1]);
q = []; oldq = [];
for epoch = 0:N
    packet = imu_packet(epoch,p);
    if mod(epoch,2)==0, packet.dvl = [epoch;epoch+1;epoch+2]; end
    if mod(epoch,3)==0, packet.depth = epoch+.25; end
    if mod(epoch,7)==0, packet.usbl = [-epoch;epoch;epoch+3]; end
    [actual,q,age,events] = stage_c_transport(packet,q,p,m,seed,n);
    for j = 1:3
        assert(numel(q.pending{j})==round(m.delay_s(j)/(p.dt*p.period.imu))+1, ...
            'Transport queue storage exceeded its fixed delay bound.');
    end
    [legacy,oldq,oldAge] = sensor_transport(packet,oldq,p,m,seed,n);
    for name = {'dvl','depth','usbl'}
        assert(isequal(actual.(name{1}),legacy.(name{1})),'Legacy transport draw/delivery pairing failed.');
    end
    near(age,oldAge,1e-15,'Legacy delivery ages');
    for j = 1:numel(events)
        e = events(j); sensor = find(strcmp(e.sensor,{'dvl','depth','usbl'}));
        assert(e.arrivalTick==packet.tick && e.acquisitionTick==packet.tick-round(m.delay_s(sensor)/p.dt));
        assert(e.id==3*uint64(e.acquisitionTick)+uint64(sensor));
        near(e.acquisitionTime,e.acquisitionTick*p.dt,0,'Acquisition time preservation');
        near(e.arrivalTime,packet.time,0,'Arrival time');
        assert(isequal(e.value,actual.(e.sensor)));
    end
end
% Acquisition outage boundaries remain distinct from arrival clock.
m = struct('delay_s',[0,.04,0],'loss',[0,0,0]); q = [];
for epoch = 0:12
    packet = imu_packet(epoch,p); packet.depth = epoch;
    [~,q,~,events] = stage_c_transport(packet,q,p,m,seed,24,[.08,.14,2]);
    depth = events(strcmp({events.sensor},'depth'));
    if ~isempty(depth)
        assert(~(depth.acquisitionTime>=.08 && depth.acquisitionTime<.14));
    end
    if epoch==5
        assert(numel(depth)==1 && abs(depth.acquisitionTime-.06)<eps, ...
            'Queued pre-outage observation did not arrive during outage.');
    end
    if epoch==9
        assert(numel(depth)==1 && abs(depth.acquisitionTime-.14)<eps, ...
            'Acquisition did not recover at the half-open outage boundary.');
    end
end
end

function s = chronological_oracle(p,cutoff,received)
% Recompute from the initial belief with only packets already received.
% The ordering and loop are separate from all production ring-buffer logic.
s = stage_c_eskf('init',p);
if ~isempty(received)
    sensorIndex = zeros(numel(received),1);
    for k = 1:numel(received)
        sensorIndex(k) = find(strcmp(received(k).sensor,{'dvl','depth','usbl'}));
    end
    [~,order] = sortrows([[received.acquisitionTick]',sensorIndex,double([received.id]')]);
    received = received(order);
end
next = 1;
for epoch = 0:cutoff
    packet = imu_packet(epoch,p);
    if epoch>0
        s = stage_c_eskf('predict',s,packet.imu,p.dt*p.period.imu,p);
    end
    while next<=numel(received) && received(next).acquisitionTick==packet.tick
        s = stage_c_eskf('update',s,received(next));
        next = next+1;
    end
end
assert(next==numel(received)+1,'Reference did not consume every received observation.');
end

function events = event_schedule(p,N)
events = empty_events; id = 1;
periods = [3,4,7];
for epoch = 0:N
    for j = 1:3
        if mod(epoch+j,periods(j))~=0, continue; end
        sensors = {'dvl','depth','usbl'};
        delay = mod(epoch+2*j,6);
        if epoch+delay>N, continue; end
        events(end+1) = event_at(sensors{j},epoch,epoch+delay,id,p); %#ok<AGROW>
        id = id+1;
    end
end
end

function e = event_at(sensor,acquisition,arrival,id,p)
t = acquisition*p.dt*p.period.imu;
switch sensor
    case 'dvl', value = [.2+.03*sin(t);-.1;.02]; R = .02*eye(3);
    case 'depth', value = .1+.02*t; R = .03;
    case 'usbl', value = [.2*t;-.1*t;.1+.02*t]; R = .04*eye(3);
end
e = struct('sensor',sensor,'value',value,'R',R,'id',uint64(id), ...
    'acquisitionTick',acquisition*p.period.imu,'acquisitionTime',t, ...
    'arrivalTick',arrival*p.period.imu,'arrivalTime',arrival*p.dt*p.period.imu);
end

function packet = imu_packet(epoch,p)
packet = struct('tick',epoch*p.period.imu,'time',epoch*p.dt*p.period.imu, ...
    'imu',[.03*cos(epoch/9);.02*sin(epoch/8);-p.gravity;.003;-.002;.015], ...
    'dvl',[],'depth',[],'usbl',[]);
end

function events = empty_events
events = struct('sensor',{},'value',{},'R',{},'id',{},'acquisitionTick',{}, ...
    'acquisitionTime',{},'arrivalTick',{},'arrivalTime',{});
end

function s = retract(s,e)
s.p = s.p+e(1:3); s.v = s.v+e(4:6);
v = e(7:9); angle = norm(v);
if angle==0, q = [1;0;0;0]; else, q = [cos(angle/2);sin(angle/2)*v/angle]; end
a = s.q; av = a(2:4); bv = q(2:4);
s.q = [a(1)*q(1)-av'*bv;a(1)*bv+q(1)*av+cross(av,bv)];
s.q = s.q/norm(s.q);
s.ba = s.ba+e(10:12); s.bg = s.bg+e(13:15);
end

function e = local_error(reference,actual)
R = stage_c_eskf('rotation',reference.q)'*stage_c_eskf('rotation',actual.q);
e = [actual.p-reference.p;actual.v-reference.v;rotation_vector(R); ...
    actual.ba-reference.ba;actual.bg-reference.bg];
end

function z = observation(s,sensor)
switch sensor
    case 'dvl', z = stage_c_eskf('rotation',s.q)'*s.v;
    case 'depth', z = s.p(3);
    case 'usbl', z = s.p;
end
end

function v = rotation_vector(R)
L = real(logm(R));
v = [L(3,2)-L(2,3);L(1,3)-L(3,1);L(2,1)-L(1,2)]/2;
end

function K = hat(v)
K = [0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];
end

function state_near(a,b,tolerance,label)
for name = {'p','v','q','ba','bg','P'}
    near(a.(name{1}),b.(name{1}),tolerance,[label,' (',name{1},')']);
end
end

function assert_spd(P)
assert(all(isfinite(P(:))) && norm(P-P','fro')<1e-11,'Invalid covariance symmetry/finiteness.');
[~,flag] = chol(P); assert(flag==0,'Covariance is not positive definite.');
end

function near(actual,expected,tolerance,label)
assert(isequal(size(actual),size(expected)) && all(isfinite(actual(:))) && ...
    max(abs(actual(:)-expected(:)))<=tolerance,'%s: maximum error %.4g exceeds %.4g.', ...
    label,max(abs(actual(:)-expected(:))),tolerance);
end
