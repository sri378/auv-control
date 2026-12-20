function log = simulate_case(c, scenario, seed, plantConfig, oracle, mismatch, experiment)
% Simulation harness owns plant truth and injects faults before sensor sampling.
if nargin < 4 || isempty(plantConfig), plantConfig = plant_config(c); end
if nargin < 5, oracle = false; end
plantMismatch = nargin>=6 && ~isempty(mismatch) && mismatch.plantActive;
sensorMismatch = nargin>=6 && ~isempty(mismatch) && mismatch.sensorActive;
if nargin < 7, experiment = struct; end
captureNav = isfield(experiment,'captureNav') && experiment.captureNav;
stageE = isfield(experiment,'stageEMode');
if stageE
    controllerMode = string(experiment.stageEMode);
    dobEnabled = controllerMode=="DOB";
    dobTimeConstant = .35;
    if isfield(experiment,'dobTimeConstant'), dobTimeConstant=experiment.dobTimeConstant; end
    integralEnabled = dobEnabled || startsWith(controllerMode,"Integral") || startsWith(controllerMode,"Oracle");
    controlShaftSum = zeros(8,1);
    dobState = [];
    offlineDobState = [];
    oracleEnabled = startsWith(controllerMode,"Oracle");
    integral = zeros(6,1);
    correction = zeros(6,1);
end
taperProbe = isfield(experiment,'taperProbe') && experiment.taperProbe;
offlineTruthControl = isfield(experiment,'offlineTruthControl') && experiment.offlineTruthControl;
stageC = isfield(c,'stageC');
if stageC
    % Keep arm, buffer policy and outage schedule inside the experiment harness.
    study = c.stageC;
    c.stageC = true; % Requests residual logging from the legacy estimator.
end
inertial = stageC && ismember(study.arm,["D","E"]);
assert(~(captureNav || taperProbe || offlineTruthControl || stageE) || ...
    (inertial && study.arm=="E" && ~scenario.adaptive && ~c.ekf.faultAware), ...
    'AUV:EffortStudy','Experiment hooks require the Stage C E shadow configuration.');
started = tic;
n = round(c.duration/c.dt);
stream = RandStream('mt19937ar','Seed',seed);
ref = trajectory_generator(0);
[R,~] = ned_kinematics(ref.pose(4:6));
initial = [ref.pose;R'*ref.velocity;ref.omega];
offset = c.ekf.initialStd(1:12).*randn(stream,12,1);
filter = struct('x',[initial;zeros(6,1)],'P',diag(c.ekf.initialStd.^2));
plant = [initial+offset;zeros(8,1)];
sensor = sensor_noise(stream,n,plantConfig);
shaftModel = zeros(8,1);
command = zeros(8,1);
request = zeros(6,1);
allocation = struct('residual',0,'infeasible',false,'error',zeros(6,1));
obs = [];
t = (0:n)*c.dt;
log = init_log(n+1);
log.time = t;
if stageC
    log.estimatorTime = nan(1,n+1);
    log.replayTime = zeros(1,n+1);
    log.bufferBytes = zeros(1,n+1);
    log.rawInnovation = nan(3,3,n+1);
    log.commonNEES = nan(3,n+1);
    log.physicalError = nan(15,n+1);
    log.imuEpoch = false(1,n+1);
    log.shadowCandidate = zeros(1,n+1);
end
if stageE
    log.integralWrench = zeros(6,n+1);
    log.compensationWrench = zeros(6,n+1);
    log.controlTime = nan(1,n+1);
    log.actuatorDiscrepancy = zeros(6,n+1);
    if dobEnabled
        log.dobTruthCorrection = zeros(6,n+1);
    end
end
if inertial
    nav = stage_c_nav_params(c,filter.x);
    mode = 'arrival';
    if study.arm=="E", mode='replay'; end
    ctx = stage_c_replay('init',nav,mode,study.maxAge);
    if captureNav
        log.navTape = struct('params',nav,'maxAge',study.maxAge, ...
            'packets',{cell(1,floor(n/c.period.imu)+1)}, ...
            'events',{cell(1,floor(n/c.period.imu)+1)});
    end
end
if sensorMismatch || stageC
    transport = [];
    log.deliveryAge_s = -ones(3,n+1);
end
traceObserver = isfield(c.obs,'trace') && c.obs.trace;
if traceObserver
    log.imuMeasurement = zeros(6,n+1);
    log.shaftEstimate = zeros(8,n+1);
    log.intervalShaftEstimate = zeros(8,n+1);
    log.observerDecisions = zeros(0,27);
end
previousWrench = zeros(6,1);
modelAccum = zeros(6,1);
shaftAccum = zeros(8,1);
navigationHealth = ones(8,1);
healthStd = zeros(8,1);
oracleAccum = zeros(6,1);
probeAmplitude = c.alloc.probeAmplitude;
nuInterval = c.dt*c.period.imu;
controlInterval = c.dt*c.period.control;
faultTick = round(scenario.faultTime/c.dt);
dropoutTicks = round(scenario.dropoutTimes/c.dt);
for tick = 0:n
    k = tick+1;
    now = t(k);
    effectiveness = ones(8,1);
    if scenario.fault && tick >= faultTick
        effectiveness(scenario.faultIndex) = 1-scenario.loss;
    end
    insideDropout = scenario.dropout && tick >= dropoutTicks(1) && tick < dropoutTicks(2);
    if plantMismatch
        [~,produced] = mismatch_actuator(plant(13:20),command,effectiveness,plantConfig,mismatch);
    else
        [~,produced] = thruster_model(plant(13:20),command,effectiveness,c);
    end
    actualWrench = c.B*produced;
    if mod(tick,c.period.imu)==0
        if plantMismatch
            [~,terms] = mismatch_vehicle(plant(1:12),actualWrench,now,plantConfig,mismatch);
        else
            [~,terms] = auv_dynamics(plant(1:12),actualWrench,plantConfig,plantConfig.current);
        end
        [packet,sensor] = sensor_sim(tick,plant(1:12),terms.specificForce,sensor,plantConfig,~insideDropout);
        if stageC && ~isempty(study.outages) && any(study.arm==["A","B"])
            if any(now>=study.outages(:,1) & now<study.outages(:,2))
                packet.dvl=[]; packet.depth=[]; packet.usbl=[];
            end
        end
        if stageC && any(study.arm==["C","D","E"])
            [packet,transport,log.deliveryAge_s(:,k),events] = stage_c_transport( ...
                packet,transport,plantConfig,mismatch,seed,n,study.outages);
        elseif sensorMismatch
            [packet,transport,log.deliveryAge_s(:,k)] = sensor_transport(packet,transport,plantConfig,mismatch,seed,n);
        end
        modeledWrench = c.B*(navigationHealth.*shaftModel);
        intervalShaft = shaftAccum/c.period.imu;
        if tick > 0
            previousWrench = modelAccum/c.period.imu;
        end
        if oracle
            % Explicit offline diagnostic intervention. No production version selects this.
            modeledWrench = actualWrench;
            previousWrench = oracleAccum/c.period.imu;
        end
        uncertainty = [];
        if c.ekf.healthUncertainty && any(healthStd)
            uncertainty = [intervalShaft,shaftModel].*healthStd;
        end
        if stageC, navClock=tic; end
        if inertial
            [ctx,state,d] = stage_c_replay('step',ctx,packet,events,nav);
            filter.x = stage_c_adapter(state,packet.imu);
            Pnav = state.P;
            log.estimatorTime(k)=toc(navClock);
            log.replayTime(k)=d.replaySeconds;
            log.bufferBytes(k)=d.bufferBytes;
            if captureNav
                sample = tick/c.period.imu+1;
                log.navTape.packets{sample} = struct('tick',packet.tick, ...
                    'time',packet.time,'imu',packet.imu);
                log.navTape.events{sample} = events;
            end
            diagnostic = struct('nis',nan(4,1),'valid',false(4,1));
            for ev = reshape(d.events,1,[])
                j = find(strcmp(ev.sensor,{'dvl','depth','usbl'}));
                diagnostic.nis(j+1)=ev.innovation.nis;
                diagnostic.valid(j+1)=true;
                r = ev.innovation.residual;
                log.rawInnovation(1:numel(r),j,k)=r;
            end
        else
            [filter,diagnostic] = ekf_estimator(filter,packet,previousWrench,modeledWrench, ...
                nuInterval*(tick>0),c,uncertainty);
            if stageC
                log.estimatorTime(k)=toc(navClock);
                Pnav=filter.P;
                log.rawInnovation(:,:,k)=diagnostic.residuals;
            end
        end
        modelAccum = zeros(6,1);
        shaftAccum = zeros(8,1);
        oracleAccum = zeros(6,1);
        obs = fault_observer(obs,filter.x,packet.imu,shaftModel,nuInterval,now,c,intervalShaft);
        if traceObserver
            log.imuMeasurement(:,k) = packet.imu;
            log.shaftEstimate(:,k) = shaftModel;
            log.intervalShaftEstimate(:,k) = intervalShaft;
            if isfield(obs,'hypothesisWinner') && mod(obs.count,round(c.obs.interval/nuInterval))==0
                log.observerDecisions(end+1,:) = [now,obs.hypothesisWinner,obs.candidate, ...
                    obs.streak,obs.index,obs.score,obs.gap,obs.singular(end),probeAmplitude, ...
                    obs.hypothesisScores',obs.hypothesisLosses',obs.health(2:3)']; %#ok<AGROW>
            end
        end
        if c.ekf.faultAware
            navigationHealth = obs.health;
            healthStd = obs.healthStd;
        end
        log.nis(:,k) = diagnostic.nis;
        log.sensor(:,k) = diagnostic.valid;
        if stageC
            log.imuEpoch(k)=true;
            log.shadowCandidate(k)=obs.candidate;
            [log.nees(k),log.commonNEES(:,k),log.physicalError(:,k)] = ...
                stage_c_score_epoch(filter.x,Pnav,[plant(1:12);sensor.bias],inertial);
        else
            log.nees(k) = state_error(filter.x,[plant(1:12);sensor.bias],filter.P);
        end
        % Current endpoint wrench is logged for auditing the command model.
        log.modelWrench(:,k) = modeledWrench;
    end
    ref = trajectory_generator(now);
    if mod(tick,c.period.control)==0
        controlEstimate = filter.x;
        if offlineTruthControl
            % Explicit offline intervention. The observer still sees only filter.x.
            controlEstimate = plant(1:12);
        end
        if stageE, controlClock = tic; end
        [request,velocityError,nominalBias] = fault_tolerant_ctrl(controlEstimate,ref,c);
        if stageE
            if integralEnabled && tick > 0
                integral = stage_e_pi(integral,velocityError,c,controlInterval,allocation.error);
            end
            if oracleEnabled && tick > 0
                % Offline actuator-only oracle. Both wrenches arise from past commands.
                residual = c.B*shaftModel-actualWrench;
                alpha = 1-exp(-controlInterval/.35);
                correction = stage_e_limit(correction+alpha*(residual-correction),c.alloc.scale);
            end
            if dobEnabled
                nominalInterval = c.B*(controlShaftSum/c.period.control);
                [correction,dobState] = stage_e_dob(dobState,controlEstimate(7:12),nominalBias, ...
                    nominalInterval,c.M,c.alloc.scale,controlInterval,dobTimeConstant);
            end
            request = request+integral+correction;
            log.controlTime(k) = toc(controlClock);
        end
        health = ones(8,1);
        if scenario.adaptive
            health = obs.health;
        end
        if obs.index ~= 0 && (taperProbe || ~(stageC && any(study.arm==["C","D","E"])))
            probeAmplitude = c.alloc.probeAfter+(probeAmplitude-c.alloc.probeAfter) ...
                *exp(-controlInterval/0.8);
        end
        [command,allocation] = thrust_allocator(request,health,command,controlInterval,now,c,probeAmplitude);
        if stageE && dobEnabled
            % Offline comparison on the realized trajectory. No scoring state feeds control.
            [~,truthTerms] = auv_dynamics(plant(1:12),zeros(6,1),c,c.modelCurrent);
            [log.dobTruthCorrection(:,k),offlineDobState] = stage_e_dob(offlineDobState, ...
                plant(7:12),truthTerms.biasWrench,nominalInterval,c.M,c.alloc.scale,controlInterval,dobTimeConstant);
            controlShaftSum(:) = 0;
        end
    end
    log.reference(:,k) = ref.pose;
    log.truth(:,k) = [plant(1:12);sensor.bias];
    log.estimate(:,k) = filter.x;
    if inertial
        % Only position standard deviations are in shared coordinates.
        log.sigma(:,k) = [sqrt(diag(state.P(1:3,1:3)));nan(15,1)];
        log.trace(k) = trace(state.P);
    else
        log.sigma(:,k) = sqrt(diag(filter.P));
        log.trace(k) = trace(filter.P);
    end
    log.command(:,k) = command;
    log.produced(:,k) = produced;
    log.trueHealth(:,k) = effectiveness;
    log.health(:,k) = obs.health;
    log.healthLS(:,k) = obs.leastSquares;
    log.navigationHealth(:,k) = navigationHealth;
    log.healthStd(:,k) = healthStd;
    log.probeAmplitude(k) = probeAmplitude;
    log.wrench(:,k) = request;
    log.actualWrench(:,k) = actualWrench;
    if stageE
        log.integralWrench(:,k) = integral;
        log.compensationWrench(:,k) = correction;
        log.actuatorDiscrepancy(:,k) = actualWrench-c.B*shaftModel;
    end
    log.allocationResidual(k) = allocation.residual;
    log.infeasible(k) = allocation.infeasible;
    log.observerResidual(:,k) = obs.residual;
    log.score(k) = obs.score;
    log.gap(k) = obs.gap;
    log.identifiable(k) = obs.identifiable;
    log.minSingular(k) = obs.singular(end);
    log.faultIndex(k) = obs.index;
    log.drop(k) = insideDropout;
    if tick < n
        if plantMismatch
            plant = mismatch_step(plant,command,effectiveness,now,plantConfig,mismatch);
        else
            plant = rk4_step(@(p) plant_rhs(p,command,effectiveness,plantConfig),plant,c.dt);
        end
        newShaft = rk4_step(@(s) thruster_model(s,command,ones(8,1),c),shaftModel,c.dt);
        averageShaft = (shaftModel+newShaft)/2;
        if stageE && dobEnabled, controlShaftSum = controlShaftSum+averageShaft; end
        shaftAccum = shaftAccum+averageShaft;
        modelAccum = modelAccum+c.B*(navigationHealth.*(shaftModel+newShaft))/2;
        if oracle
            if plantMismatch
                [~,lastProduced] = mismatch_actuator(plant(13:20),command,effectiveness,plantConfig,mismatch);
            else
                lastProduced = effectiveness.*plant(13:20);
            end
            oracleAccum = oracleAccum+(actualWrench+plantConfig.B*lastProduced)/2;
        end
        shaftModel = newShaft;
    end
end
log.detection = obs.detectedAt;
log.runtime = toc(started);
log.seed = seed;
log.case = scenario;
log.trackingError = log.truth(1:6,:)-log.reference;
log.trackingError(4:6,:) = wrap_angle(log.trackingError(4:6,:));
log.estimationError = log.estimate-log.truth;
log.estimationError(4:6,:) = wrap_angle(log.estimationError(4:6,:));
end

function dy = plant_rhs(y,command,effectiveness,c)
[shaftRate,produced] = thruster_model(y(13:20),command,effectiveness,c);
dy = [auv_dynamics(y(1:12),c.B*produced,c,c.current);shaftRate];
end

function q = state_error(estimate,truth,P)
error = estimate-truth;
error(4:6) = wrap_angle(error(4:6));
z = chol(P,'lower')\error;
q = z'*z;
end

function sensor = sensor_noise(stream,n,c)
count = @(f) floor(n/c.period.(f))+1;
sensor.bias = [c.sensor.accelBias*randn(stream,3,1);c.sensor.gyroBias*randn(stream,3,1)];
sensor.walk = randn(stream,6,count('imu'));
sensor.imu = randn(stream,6,count('imu'));
sensor.dvl = randn(stream,3,count('dvl'));
sensor.depth = randn(stream,1,count('depth'));
sensor.usbl = randn(stream,3,count('usbl'));
end

function log = init_log(n)
sizes = struct('reference',6,'truth',18,'estimate',18,'sigma',18,'trace',1, ...
    'command',8,'produced',8,'trueHealth',8,'health',8,'healthLS',8,'navigationHealth',8, ...
    'healthStd',8,'probeAmplitude',1,'wrench',6, ...
    'actualWrench',6,'modelWrench',6,'allocationResidual',1,'observerResidual',6, ...
    'score',1,'gap',1,'minSingular',1,'faultIndex',1,'nis',4,'nees',1);
names = fieldnames(sizes);
log = struct;
for j = 1:numel(names)
    name = names{j};
    log.(name) = zeros(sizes.(name),n);
end
log.sensor = false(4,n);
log.drop = false(1,n);
log.identifiable = false(1,n);
log.infeasible = false(1,n);
end
