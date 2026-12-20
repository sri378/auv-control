function obs = fault_observer(obs, estimate, imu, modeledThrust, dt, time, c, intervalShaft)
if isempty(obs)
    count = round(c.obs.window/dt);
    obs = struct('health',ones(8,1),'estimate',ones(8,1),'leastSquares',ones(8,1), ...
        'score',0,'gap',0,'index',0,'candidate',0,'streak',0,'detectedAt',-1, ...
        'singular',zeros(8,1),'identifiable',false,'count',0, ...
        'lastRate',imu(4:6)-estimate(16:18),'fResidual',zeros(6,1), ...
        'fRegressor',zeros(6,8),'bufferY',zeros(6,count), ...
        'bufferG',zeros(6,8,count),'residual',zeros(6,1),'healthStd',zeros(8,1));
    if c.obs.refineHealth
        obs.alignedY = zeros(6,count);
        obs.alignedG = zeros(6,8,count);
        obs.alignedResidual = zeros(6,1);
        obs.alignedRegressor = zeros(6,8);
        obs.previousEndpoint = [];
    end
    return
end
x = estimate(1:12);
[~,model] = auv_dynamics(x,zeros(6,1),c,c.modelCurrent);
angularRate = imu(4:6)-estimate(16:18);
linearAccel = imu(1:3)-estimate(13:15)+model.R'*[0;0;c.gravity] ...
             -skew(x(10:12))*x(7:9);
angularAccel = (angularRate-obs.lastRate)/dt;
observed = c.M*[linearAccel;angularAccel]+model.biasWrench;
obs.lastRate = angularRate;
nominal = c.B*modeledThrust;
% Loss makes residual positive
mix = 1-exp(-dt/c.obs.filterTime);
obs.fResidual = obs.fResidual+mix*((nominal-observed)./c.obs.scale-obs.fResidual);
G = (c.B.*modeledThrust')./c.obs.scale;
obs.fRegressor = obs.fRegressor+mix*(G-obs.fRegressor);
obs.residual = obs.fResidual.*c.obs.scale;
n = size(obs.bufferY,2);
obs.count = obs.count+1;
slot = mod(obs.count-1,n)+1;
obs.bufferY(:,slot) = obs.fResidual;
obs.bufferG(:,:,slot) = obs.fRegressor;
if c.obs.refineHealth
    % Align gyro interval terms
    endpoint = c.M(:,1:3)*linearAccel+model.biasWrench;
    if isempty(obs.previousEndpoint), obs.previousEndpoint = endpoint; end
    intervalObserved = (endpoint+obs.previousEndpoint)/2+c.M(:,4:6)*angularAccel;
    obs.previousEndpoint = endpoint;
    aligned = (c.B*intervalShaft-intervalObserved)./c.obs.scale;
    alignedB = (c.B.*intervalShaft')./c.obs.scale;
    obs.alignedResidual = obs.alignedResidual+mix*(aligned-obs.alignedResidual);
    obs.alignedRegressor = obs.alignedRegressor+mix*(alignedB-obs.alignedRegressor);
    obs.alignedY(:,slot) = obs.alignedResidual;
    obs.alignedG(:,:,slot) = obs.alignedRegressor;
end
if obs.count < n || mod(obs.count,round(c.obs.interval/dt)) ~= 0
    return
end
% Remove constant wrench offsets
Y = obs.bufferY-mean(obs.bufferY,2);
G = obs.bufferG-mean(obs.bufferG,3);
Z = reshape(permute(G,[1 3 2]),[],8)/sqrt(n);
y = Y(:)/sqrt(n);
energy = sum(Z.^2,1)';
obs.singular = svd(Z);
obs.identifiable = obs.singular(end) >= c.obs.minSingular;
rhs = Z'*y;
allLoss = (Z'*Z+c.obs.ridge*eye(8))\rhs;
obs.leastSquares = 1-min(max(allLoss,0),1);
loss = min(max(rhs./(energy+c.obs.ridge),0),1);
reduction = max(2*loss.*rhs-loss.^2.*energy,0);
reduction(sqrt(energy)<c.obs.minRms) = 0;
[scores,order] = sort(sqrt(reduction),'descend');
obs.score = scores(1);
obs.gap = scores(1)-scores(2);
winner = order(1);
if isfield(c.obs,'trace') && c.obs.trace
    obs.hypothesisScores = sqrt(reduction);
    obs.hypothesisLosses = loss;
    obs.hypothesisWinner = winner;
end
obs.estimate = ones(8,1);
qualified = obs.identifiable && obs.score >= c.obs.minScore ...
    && obs.gap >= c.obs.minGap && loss(winner) >= c.obs.minLoss;
if qualified
    obs.estimate(winner) = 1-loss(winner);
end
if ~qualified
    obs.streak = 0;
    obs.candidate = 0;
elseif obs.candidate == winner
    obs.streak = obs.streak+1;
else
    obs.candidate = winner;
    obs.streak = 1;
end
if obs.index == 0 && obs.streak >= c.obs.persistence
    obs.index = winner;
    obs.detectedAt = time;
end
if c.obs.refineHealth && obs.index ~= 0
    obs = refine(obs,slot,n,dt,c);
elseif qualified && winner == obs.index
    obs.health(winner) = obs.health(winner)+c.obs.healthBlend*(1-loss(winner)-obs.health(winner));
end
end

function obs = refine(obs,slot,n,dt,c)
index = obs.index;
order = [slot+1:n,1:slot];
g = reshape(obs.alignedG(:,index,order),6,n);
y = obs.alignedY(:,order);
g = g-mean(g,2);
y = y-mean(y,2);
energy = sum(g.^2,'all');
if sqrt(energy/n) < c.obs.minRms
    return
end
denominator = energy+0.01*n;
loss = min(max(sum(g.*y,'all')/denominator,0),1);
% Cluster correlated scores
samplesPerBlock = round(2*c.obs.filterTime/dt);
blocks = floor(n/samplesPerBlock);
cut = blocks*samplesPerBlock;
score = sum(g.*(y-loss*g),1);
blockScores = sum(reshape(score(end-cut+1:end),samplesPerBlock,blocks),1);
se = sqrt(blocks*var(blockScores))/denominator;
obs.healthStd(index) = min(se,0.5);
blend = 0.42/(1+(se/0.15)^2);
obs.health(index) = obs.health(index)+blend*(1-loss-obs.health(index));
end
