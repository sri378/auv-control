function validation_suite(root)
c = config;
a = scenarios;
seed = 101;
passed = 0;
fprintf('Stage 1 | Dynamics and propulsion geometry\n');
check(@() rotations(),'01 rotation and NED transforms');
check(@() mass(c),'02 mass symmetry and positive definiteness');
check(@() coriolis(c),'03 Coriolis skew symmetry and power');
check(@() damping(c),'04 dissipative drag');
check(@() restoring(c),'05 hydrostatic equilibrium and roll stiffness');
check(@() geometry(c),'06 nominal and failed allocation geometry');
check(@() moment(c),'07 single-thruster force and moment');
check(@() actuators(c),'08 saturation, asymmetry, slew and loss');
check(@() integration(c),'09 RK4 order on nonlinear plant');
fprintf('Stage 2 | Sensors and estimation\n');
check(@() sampling(c,false),'10 sensor rates and deterministic integer ticks');
check(@() sampling(c,true),'11 USBL packet absence at dropout boundaries');
check(@() filter_test(c),'12 Joseph covariance and aiding during USBL outage');
check(@() jacobians(c),'13 nonlinear dynamics and IMU Jacobian checks');
fprintf('Stage 3 | Nominal closed-loop tracking\n');
healthy = simulate_case(c,a(1),seed);
check(@() nominal(healthy),'14 nominal closed-loop bounds and no alarms');
check(@() reproducible(healthy,c,a(1),seed),'15 exact same-seed reproducibility');
fprintf('Stage 4 | Fault observer\n');
standard = simulate_case(c,a(4),seed);
check(@() separation(root,standard),'16 observer separation and isolated fault');
fprintf('Stage 5 | Adaptive allocation and combined faults\n');
check(@() degraded(c),'17 bounded allocator KKT checks and wrench recovery');
adaptive = simulate_case(c,a(5),seed);
check(@() combined(c,standard,adaptive),'18 combined faults, navigation and load redistribution');
check(@() finite_outputs(c,{healthy,standard,adaptive}),'19 finite simulation and metric outputs');
check(@() dependencies(root),'20 base MATLAB dependency audit');
fprintf('Optimisation regressions\n');
check(@() audit_regression(root,c,a),'21 isolated plant interface and archived numeric equivalence');
check(@() onset_metrics(adaptive,c),'22 onset-relative metric and detection delay');
check(@() causal_prediction(c,a(5),adaptive,seed),'23 causal actuator prediction from prior observer state');
check(@() health_covariance(c),'24 shared wrench uncertainty and positive covariance');
check(@() smooth_allocation(),'25 smooth constrained allocation with a feasible KKT solution');
check(@() stage_a_persistence(a(5)),'26 Stage A persistence-only isolation regression');
check(@() stage_a_guarded(a(5)),'27 guarded isolation on a matched development failure');
check(@() matched_archive(root,a),'28 all-zero mismatch preserves archived V1 and exact default execution');
check(@() structural_plant(c),'29 dissipative cross drag, current derivative, and actuator bounds');
check(@() delayed_delivery(c),'30 causal sampled transport, repeatable losses, and acquisition outage');
fprintf('PASS | %d validation groups.\n',passed);

    function check(test,name)
        try
            test();
            fprintf('  PASS %s\n',name);
            passed = passed+1;
        catch failure
            fprintf(2,'  FAIL %s | %s\n',name,failure.message);
            fprintf(2,'FAIL | %d checks passed before failure.\n',passed);
            rethrow(failure)
        end
    end
end

function matched_archive(root,cases)
c = performance_config("V1");
archive = load(fullfile(root,'tests','fixtures','benchmark_logs.mat'),'logs');
metrics = readtable(fullfile(root,'results','benchmark_metrics.csv'),'TextType','string');
metrics = renamevars(metrics,["PositionAfter15sRMSE_m","InfeasibleRequests_pct"], ...
    ["PositionPostOnsetRMSE_m","AboveAllocationResidualThreshold_pct"]);
disabled = mismatch_spec;
exact = 0;
compared = 0;
for j = 1:numel(cases)
    actual = simulate_case(c,cases(j),c.benchmarkSeed,plant_config(c),false,disabled);
    wanted = archive.logs(j);
    for name = string(fieldnames(wanted))'
        if name~="runtime" && (isnumeric(wanted.(name)) || islogical(wanted.(name)))
            numerical_match(actual.(name),wanted.(name),name);
            compared = compared+1;
            exact = exact+isequal(actual.(name),wanted.(name));
        end
    end
    row = benchmark_metrics(actual,c);
    for name = string(metrics.Properties.VariableNames)
        value = metrics.(name)(j,:);
        if name~="Runtime_s" && isfield(row,name) && ...
                (isnumeric(row.(name)) || islogical(row.(name)))
            numerical_match(row.(name),value,name);
        end
    end
    legacy = simulate_case(c,cases(j),c.benchmarkSeed);
    assert(isequal(rmfield(actual,'runtime'),rmfield(legacy,'runtime')), ...
        'Explicitly disabling mismatch changed the default V1 execution.');
    assert(isequaln(rmfield(row,'Runtime_s'),rmfield(benchmark_metrics(legacy,c),'Runtime_s')));
end
fprintf('    V1 archive | %d/%d trajectory fields bit-identical, all within tolerance.\n',exact,compared);
end

function numerical_match(actual,wanted,name)
assert(isequal(size(actual),size(wanted)));
tol = 1e-8+1e-10*max(abs(double(wanted)),[],'all');
assert(max(abs(double(actual)-double(wanted)),[],'all')<=tol, ...
    'Archived V1 trajectory or metric changed in %s.',name);
end

function structural_plant(c)
p = plant_config(c);
p.current = zeros(3,1);
zero = zeros(6,1);
m = mismatch_spec([3 0 0 0]);
for velocity = [1 .2 0;0 -.3 1;0 .5 0;0 .1 0;0 -.5 .2;0 .4 0]
    x = [zeros(6,1);velocity];
    nominal = auv_dynamics(x,zero,p,p.current);
    perturbed = mismatch_vehicle(x,zero,0,p,m);
    extra = p.M*(perturbed(7:12)-nominal(7:12));
    assert(velocity'*extra<0);
    if velocity(1)==1, assert(norm(extra(2:6))>1); end
end
m = mismatch_spec([0 0 3 0]);
t = 3;
x = zeros(12,1);
phase = m.currentFrequency*t+m.currentPhase;
instant = m.currentAmplitude.*sin(phase);
derivative = m.currentAmplitude.*m.currentFrequency.*cos(phase);
static = auv_dynamics(x,zero,p,instant);
moving = mismatch_vehicle(x,zero,t,p,m);
assert(norm(p.M*(moving(7:12)-static(7:12))-p.MA(:,1:3)*derivative)<1e-12);

m = mismatch_spec([0 3 0 0]);
z = zeros(8,1);
[rate,~] = mismatch_actuator(z,0.5*m.deadZone*ones(8,1),ones(8,1),p,m);
assert(all(rate==0));
for limit = {p.thruster.low,p.thruster.high}
    command = limit{1};
    [rate,force] = mismatch_actuator(command,command,0.3*ones(8,1),p,m);
    assert(max(abs(rate))<1e-12 && isequal(force,0.3*command));
end
[rate,~] = mismatch_actuator(z,p.thruster.high,ones(8,1),p,m);
assert(all(rate<=p.thruster.slew));
end

function delayed_delivery(c)
p = plant_config(c);
m = mismatch_spec([0 0 0 3]);
n = 800;
streamA = [];
streamB = [];
delivered = zeros(3,1);
names = {'dvl','depth','usbl'};
period = [p.period.dvl,p.period.depth,p.period.usbl];
for tick = 0:p.period.imu:n
    packet = struct('tick',tick,'time',tick*p.dt,'imu',ones(6,1),'dvl',[],'depth',[],'usbl',[]);
    for j = 1:3
        if mod(tick,period(j))==0 && ~(j==3 && tick>=300 && tick<500)
            packet.(names{j}) = tick*ones(1+2*(j~=2),1);
        end
    end
    [a,streamA,ageA] = sensor_transport(packet,streamA,p,m,8511,n);
    [b,streamB,ageB] = sensor_transport(packet,streamB,p,m,8511,n);
    assert(isequal(a,b) && isequal(ageA,ageB) && isequal(a.imu,packet.imu));
    for j = 1:3
        if ~isempty(a.(names{j}))
            src = a.(names{j})(1);
            assert(src<tick && mod(src,period(j))==0 && streamA.kept(j,src+1));
            assert(abs((tick-src)*p.dt-m.delay_s(j))<1e-14 && abs(ageA(j)-m.delay_s(j))<1e-14);
            if j==3, assert(src<300 || src>=500); end
            delivered(j) = delivered(j)+1;
        end
    end
end
assert(all(delivered>0) && delivered(1)<floor((n-round(m.delay_s(1)/p.dt))/period(1))+1);
end

function stage_a_guarded(scenario)
base = performance_config("StageA");
guarded = performance_config("StageAGuarded");
expected = base;
expected.obs.minLoss = 0.23;
assert(isequal(guarded,expected));
before = simulate_case(base,scenario,8373);
after = simulate_case(guarded,scenario,8373);
pre = before.time<=before.detection;
assert(isequal(before.estimate(:,pre),after.estimate(:,pre)));
assert(before.faultIndex(end)~=scenario.faultIndex && after.faultIndex(end)==scenario.faultIndex);
assert_complete_log(after);
end

function stage_a_persistence(scenario)
frozen = performance_config("V6");
candidate = performance_config("StageA");
expected = frozen;
expected.obs.persistence = 3;
assert(isequal(candidate,expected));
candidate.obs.trace = true;
frozen.obs.trace = true;
before = simulate_case(frozen,scenario,177);
after = simulate_case(candidate,scenario,177);
pre = before.time<=before.detection;
assert(isequal(before.estimate(:,pre),after.estimate(:,pre)));
assert(before.faultIndex(end)==3 && after.faultIndex(end)==2);
assert(abs(before.detection-15.9)<1e-12 && abs(after.detection-16.2)<1e-12);
assert_complete_log(after);
end

function audit_regression(root,c,cases)
p = plant_config(c);
assert(~isfield(c,'current') && isfield(p,'current'));
archive = load(fullfile(root,'tests','fixtures','benchmark_logs.mat'),'logs');
d = simulate_case(c,cases(4),c.benchmarkSeed,p);
e = simulate_case(c,cases(5),c.benchmarkSeed,p);
b = simulate_case(c,cases(2),c.benchmarkSeed,p);
for field = ["truth","estimate","command","nis","nees","score","health"]
    for pair = {d,4;e,5}'
        actual = pair{1}.(field);
        wanted = archive.logs(pair{2}).(field);
        assert(max(abs(actual-wanted),[],'all')<1e-8+1e-10*max(abs(wanted),[],'all'), ...
            'Archived numeric history changed in %s.',field);
    end
end
k = d.time<=d.detection;
assert(d.detection==b.detection && d.detection==e.detection);
assert(isequal(d.score(k),e.score(k),b.score(k)) && isequal(d.truth(:,k),e.truth(:,k),b.truth(:,k)));
end

function onset_metrics(log,c)
log.case.faultTime = 11.001;
m = benchmark_metrics(log,c);
assert(m.EvaluationStart_s==11 && m.FaultOnset_s==11);
assert(abs(m.PositionPostOnsetRMSE_m- ...
    sqrt(mean(sum(log.trackingError(1:3,log.time>=11).^2,1))))<1e-12);
assert(abs(m.DetectionDelay_s-(log.detection-11))<1e-12);
log.case.fault = false;
m = benchmark_metrics(log,c);
assert(m.FaultOnset_s==-1 && ~m.FaultDetected);
end

function causal_prediction(c,scenario,legacy,seed)
online = performance_config("V2");
log = simulate_case(online,scenario,seed);
k = find(log.faultIndex~=0,1);
assert(log.detection==legacy.detection && isequal(log.estimate(:,1:k),legacy.estimate(:,1:k)));
next = k+c.period.imu;
shaft = log.produced(:,next)./log.trueHealth(:,next);
expected = c.B*(log.navigationHealth(:,k).*shaft);
assert(norm(log.modelWrench(:,next)-expected)<1e-11);
assert(norm(log.modelWrench(:,next)-log.actualWrench(:,next))>1e-3);
assert_complete_log(log);
end

function health_covariance(c)
filter = struct('x',zeros(18,1),'P',diag(c.ekf.initialStd.^2));
packet = struct('imu',[],'dvl',[],'depth',[],'usbl',[]);
w = zeros(6,1);
dt = c.dt*c.period.imu;
factor = zeros(8,2);
factor(2,:) = [4,5];
base = ekf_estimator(filter,packet,w,w,dt,c);
augmented = ekf_estimator(filter,packet,w,w,dt,c,factor);
D = augmented.P-base.P;
assert(trace(D)>0 && min(eig(D))>-1e-13 && rank(D,1e-11)==1);
packet.imu = [0;0;-c.gravity;zeros(3,1)];
[corrected,diagnostic] = ekf_estimator(filter,packet,w,w,dt,c,factor);
[~,status] = chol(corrected.P);
assert(status==0 && norm(corrected.P-corrected.P','fro')<1e-12 && isfinite(diagnostic.nis(1)));
end

function smooth_allocation()
c = performance_config("V6");
previous = zeros(8,1);
wrench = [120;-160;100;30;25;-54];
health = ones(8,1);
health(2) = 0.32;
[u,info] = thrust_allocator(wrench,health,previous,0.02,9,c);
assert(all(u>=c.thruster.low & u<=c.thruster.high));
assert(all(abs(u-previous)<=0.02*c.thruster.slew+1e-10));
assert(info.kkt<1e-9 && abs(info.residual-norm((wrench-c.B*(health.*u))./c.alloc.scale))<1e-12);
end

function rotations()
e = [0.3;-0.4;1.2];
[R,T] = ned_kinematics(e);
assert(norm(R'*R-eye(3),'fro')<1e-12 && abs(det(R)-1)<1e-12);
[R90,~] = ned_kinematics([0;0;pi/2]);
assert(norm(R90*[1;0;0]-[0;1;0])<1e-12);
omega = [0.4;0.3;-0.1];
h = 1e-6;
[Rplus,~] = ned_kinematics(e+h*T*omega);
[Rminus,~] = ned_kinematics(e-h*T*omega);
assert(norm((Rplus-Rminus)/(2*h)-R*skew(omega),'fro')<1e-8);
end

function mass(c)
for M = {c.M,c.MRB,c.MA}
    assert(norm(M{1}-M{1}','fro')<1e-12);
    [~,p] = chol(M{1});
    assert(p==0);
end
end

function coriolis(c)
nu = [0.9;-0.25;0.21;0.19;-0.31;0.54];
[~,term] = auv_dynamics([zeros(6,1);nu],zeros(6,1),c,c.modelCurrent);
vr = nu-[c.modelCurrent;zeros(3,1)];
assert(norm(term.CRB+term.CRB','fro')<1e-12 && abs(nu'*term.CRB*nu)<1e-12);
assert(norm(term.CA+term.CA','fro')<1e-12 && abs(vr'*term.CA*vr)<1e-12);
end

function damping(c)
vr = [-1;0.3;0.2;0.4;-0.6;0.8];
[~,terms] = auv_dynamics([zeros(6,1);vr+[c.modelCurrent;zeros(3,1)]],zeros(6,1),c,c.modelCurrent);
assert(vr'*terms.drag>0 && all(vr.*terms.drag>0));
end

function restoring(c)
[dx,term] = auv_dynamics(zeros(12,1),zeros(6,1),c,zeros(3,1));
assert(norm(dx)<1e-12 && norm(term.restoring)<1e-12);
x = zeros(12,1); x(4) = 0.08;
dx = auv_dynamics(x,zeros(6,1),c,zeros(3,1));
assert(dx(10)<0);
end

function geometry(c)
assert(isequal(size(c.B),[6 8]));
report = geometry_metrics(c);
assert(all(report.Rank==6) && all(report.S6>0) && all(report.Condition<6));
assert(all(report{:,10:15}<0,"all") && all(report{:,16:21}>0,"all"));
assert(norm(c.B*c.alloc.probeModes,'fro')<1e-12);
end

function moment(c)
assert(norm(c.B(:,5)-[0;0;1;0.30;-0.45;0])<1e-12);
assert(norm(c.B(:,2)-[1;1;0;0;0;0.89]/sqrt(2))<1e-12);
assert(max(abs(vecnorm(c.B(1:3,:))-1))<1e-12);
end

function actuators(c)
[r,f] = thruster_model(20*ones(8,1),1e4*ones(8,1),0.3*ones(8,1),c);
assert(all(r==c.thruster.slew) && all(f==6));
[r,~] = thruster_model(c.thruster.low,-1e4*ones(8,1),ones(8,1),c);
assert(all(r==0) && all(c.thruster.high>-c.thruster.low));
[r,~] = thruster_model(zeros(8,1),ones(8,1),ones(8,1),c);
assert(norm(r-ones(8,1)/c.thruster.lag)<1e-12);
end

function integration(c)
rhs = @(x) auv_dynamics(x,[18;-10;17;2;-3;5],c,c.modelCurrent);
x = [0;1;2;0.17;0.12;0.35;0.65;-0.38;0.38;0.42;-0.31;0.42];
solution = zeros(12,3);
steps = [0.04,0.02,0.0003125];
[R,~] = ned_kinematics(x(4:6));
flowSign = sign(x(7:12)-[R'*c.modelCurrent;zeros(3,1)]);
for j = 1:3
    y = x;
    for k = 1:round(0.16/steps(j))
        y = rk4_step(rhs,y,steps(j));
        [R,~] = ned_kinematics(y(4:6));
        assert(all(sign(y(7:12)-[R'*c.modelCurrent;zeros(3,1)])==flowSign), ...
            'RK4 test trajectory left the smooth relative-flow regime.');
    end
    solution(:,j) = y;
end
ratio = norm(solution(:,1)-solution(:,3))/norm(solution(:,2)-solution(:,3));
assert(ratio>12 && ratio<20,'Unexpected convergence ratio %g.',ratio);
end

function sampling(c,withDrop)
n = round(c.duration/c.dt);
state = sensor_fixture(c,n);
counts = zeros(1,4);
for tick = 0:n
    available = ~withDrop || tick*c.dt<22 || tick*c.dt>=27;
    [p,state] = sensor_sim(tick,zeros(12,1),zeros(3,1),state,c,available);
    counts = counts+[~isempty(p.imu),~isempty(p.dvl),~isempty(p.depth),~isempty(p.usbl)];
    assert(p.tick==tick && p.time==tick*c.dt);
    if withDrop && ismember(tick,[4400 4500 5300 5400])
        assert(isempty(p.usbl)==(tick<5400));
    end
end
assert(isequal(counts,[4001 801 401 81-10*withDrop]));
end

function filter_test(c)
c.modelCurrent = zeros(3,1);
F = struct('x',zeros(18,1),'P',diag(c.ekf.initialStd.^2));
F.x(1:3) = [0.12;-0.20;0.10];
F.x(4:6) = [0.08;-0.05;0.03];
packet = struct('imu',[0;0;-c.gravity;0;0;0],'dvl',zeros(3,1),'depth',0,'usbl',zeros(3,1));
for k = 1:800
    if k==301, packet.usbl = []; end
    [F,diagRun] = ekf_estimator(F,packet,zeros(6,1),zeros(6,1),0.01,c);
    assert(norm(F.P-F.P','fro')<1e-12 && min(eig(F.P))>=0);
    assert(all(diagRun.valid(1:3)) && diagRun.valid(4)==(k<=300));
    if k==300, before = trace(F.P(1:2,1:2)); end
end
assert(trace(F.P(1:2,1:2))>before && norm(F.x(1:3))<0.04);
end

function state = sensor_fixture(c,n)
count = @(f) floor(n/c.period.(f))+1;
state = struct('bias',zeros(6,1),'walk',zeros(6,count('imu')), ...
    'imu',zeros(6,count('imu')),'dvl',zeros(3,count('dvl')), ...
    'depth',zeros(1,count('depth')),'usbl',zeros(3,count('usbl')));
end

function jacobians(c)
states = [0.2 -0.4;0.5 0.1;3 5;0.23 -0.32;-0.24 0.17;0.88 -2.5; ...
          0.59 -0.47;-0.28 0.38;0.37 0.19;0.28 -0.33;-0.14 0.22;0.12 0.41];
h = 2e-6;
tau = [32;-21;14;4;2;-9];
for x = states
    [~,~,A,H] = auv_dynamics(x,tau,c,c.modelCurrent);
    An = zeros(12);
    Hn = zeros(3,12);
    for j = 1:12
        d = zeros(12,1); d(j) = h;
        [fp,p] = auv_dynamics(x+d,tau,c,c.modelCurrent);
        [fm,m] = auv_dynamics(x-d,tau,c,c.modelCurrent);
        An(:,j) = (fp-fm)/(2*h);
        Hn(:,j) = (p.specificForce-m.specificForce)/(2*h);
    end
    assert(max(abs(A-An),[],'all')<5e-7 && max(abs(H-Hn),[],'all')<5e-7);
end
end

function nominal(log)
position = vecnorm(log.trackingError(1:3,:));
assert(sqrt(mean(position.^2))<0.5 && max(position)<1.0 && log.detection==-1);
dt = 1e-4;
for t = [0,8,20,33,40]
    a = trajectory_generator(t-dt);
    b = trajectory_generator(t+dt);
    ref = trajectory_generator(t);
    d = b.pose-a.pose;
    d(4:6) = wrap_angle(d(4:6));
    assert(norm(d/(2*dt)-[ref.velocity;ref.eulerRate])<1e-8);
    assert(norm((b.velocity-a.velocity)/(2*dt)-ref.accel)<1e-8);
    assert(norm((b.omega-a.omega)/(2*dt)-ref.angularAccel)<1e-8);
end
end

function reproducible(reference,c,scenario,seed)
repeat = simulate_case(c,scenario,seed);
for field = ["truth","estimate","command","nis","score"]
    assert(isequal(reference.(field),repeat.(field)));
end
end

function separation(root,log)
source = lower(fileread(which('fault_observer')));
assert(~any(contains(source,["truehealth","simul","faulttime","faultindex","scenario","rand("])));
assert(log.detection>=15 && log.detection<20 && log.faultIndex(end)==2);
assert(max(log.score(log.time<15))<0.15);
assert(any(log.identifiable(log.time>15)));
end

function degraded(c)
health = ones(8,1); health(2) = 0.30;
tau = [68;-31;49;9;-11;15];
[u,info] = thrust_allocator(tau,health,zeros(8,1),1,0,c);
standard = thrust_allocator(tau,ones(8,1),zeros(8,1),1,0,c);
assert(norm(tau-c.B*(health.*u))<norm(tau-c.B*(health.*standard)));
assert(info.residual<0.025 && all(u<=c.thruster.high) && all(u>=c.thruster.low));
[u,info] = thrust_allocator(100*tau,health,zeros(8,1),0.02,0,c);
assert(all(abs(u)<=0.02*c.thruster.slew+1e-10) && info.infeasible && info.kkt<1e-9);
end

function combined(c,d,e)
before = e.time<e.detection;
assert(isequal(d.command(:,before),e.command(:,before)));
expected = (e.time>=22 & e.time<27);
assert(isequal(expected,e.drop) && ~any(e.sensor(4,expected)) && any(e.sensor(1,expected)));
assert(e.faultIndex(end)==2 && abs(e.health(2,end)-0.30)<0.25);
assert(max(abs(d.command-e.command),[],'all')>1 && ...
    all(abs(diff(e.command,1,2))<=c.thruster.slew*c.dt*c.period.control+1e-8,'all'));
end

function finite_outputs(c,logs)
for j = 1:numel(logs)
    assert_complete_log(logs{j});
    row = benchmark_metrics(logs{j},c);
    assert(row.MaxCommandSlew_Nps<=max(c.thruster.slew)+1e-8);
    for f = string(fieldnames(row))'
        assert(~isnumeric(row.(f)) || all(isfinite(row.(f)),'all'));
    end
end
end

function dependencies(root)
files = [dir(fullfile(root,'*.m'));dir(fullfile(root,'src','**','*.m'));dir(fullfile(root,'experiments','**','*.m'));dir(fullfile(root,'tests','*.m'))];
paths = fullfile({files.folder},{files.name});
[~,products] = matlab.codetools.requiredFilesAndProducts(paths);
assert(isequal(string({products.Name}),"MATLAB"), ...
    'Reported MathWorks products: %s',strjoin({products.Name},', '));
end
