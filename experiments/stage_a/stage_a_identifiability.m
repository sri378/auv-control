function stage_a_identifiability()
% Offline local sensitivity, conditioned on each recorded command history.
out = fullfile('results','stage_a');
data = load(fullfile(out,'trace_logs.mat'),'runs','labels');
c = performance_config("V6");
p = plant_config(c);
runs = ["Healthy0","Healthy12","Healthy20","V5","V6","Fault0","Fault12","Fault20"];
names = ["Nominal","Before loss","First T3 window","V6 latch","T2 recovery","After taper"];
ends = [13,14.9,15.8,15.9,16.2,21];
metrics = {};
correlations = {};
information = {};
for run = runs
    log = data.runs{data.labels==run};
    imu = find(log.sensor(1,:));
    shaft = log.produced./log.trueHealth;
    shaftSamples = shaft(:,imu);
    time = log.time(imu);
    mix = 1-exp(-c.dt*c.period.imu/c.obs.filterTime);
    filtered = filter(mix,[1 -(1-mix)],shaftSamples,[],2);
    gated = shaftSamples.*(time>=log.case.faultTime);
    gated = filter(mix,[1 -(1-mix)],gated,[],2);
    for j = 1:numel(ends)
        blocks = round(c.obs.window/(c.dt*c.period.imu));
        [~,last] = min(abs(time-ends(j)));
        k = last-blocks+1:last;
        Z = wrench_matrix(c,shaftSamples(:,k),ones(6,1),false);
        record(run,names(j),"Raw wrench",time(k),Z);
        Z = wrench_matrix(c,filtered(:,k),c.obs.scale,true);
        record(run,names(j),"Observer regressors",time(k),Z);
        if ismember(j,[1 4 6])
            Z = sensor_matrix(log,imu(k),shaft,p,false);
            record(run,names(j),"Sensor, nuisance removed",time(k),Z);
        end
        if log.case.fault && ismember(j,[3 4 5])
            Z = wrench_matrix(c,gated(:,k),c.obs.scale,true);
            record(run,names(j),"Observer, onset gated",time(k),Z);
            if j==4
                Z = sensor_matrix(log,imu(k),shaft,p,true);
                record(run,names(j),"Sensor, onset gated",time(k),Z);
            end
        end
    end
end
writetable(vertcat(metrics{:}),fullfile(out,'sensitivity_windows.csv'));
writetable(vertcat(correlations{:}),fullfile(out,'column_correlations.csv'));
writetable(vertcat(information{:}),fullfile(out,'information_matrices.csv'));

    function record(run,window,kind,t,Z)
        % RMS normalization permits comparison of equally processed windows.
        Z = Z/sqrt(numel(t));
        sv = svd(Z);
        F = Z'*Z;
        norms = sqrt(diag(F));
        C = F./max(norms*norms',realmin);
        separation = @(a,b) norm(0.70*Z(:,a)-Z(:,b)* ...
            min(max(0.70*F(b,a)/max(F(b,b),realmin),0),1));
        metrics{end+1} = [table(run,window,kind,t(1),t(end),numel(t),rank(Z), ...
            sv(end),sv(1)/max(sv(end),realmin),C(2,3),separation(2,3),separation(3,2), ...
            'VariableNames',{'Run','Window','Sensitivity','Start_s','End_s','IMUSamples','Rank', ...
            'SigmaMin','Condition','CorrT2T3','T2vsFittedT3','T3vsFittedT2'}), ...
            array2table(sv','VariableNames',"Sigma"+(1:8))];
        pairs = nchoosek(1:8,2);
        corr = C(sub2ind([8 8],pairs(:,1),pairs(:,2)));
        correlations{end+1} = table(repmat(run,28,1),repmat(window,28,1),repmat(kind,28,1), ...
            pairs(:,1),pairs(:,2),corr,'VariableNames',{'Run','Window','Sensitivity','I','J','Correlation'});
        [ix,jx] = ndgrid(1:8);
        % Sensor-model matrices are whitened and projected. The other rows
        % store Gram matrices in their indicated engineering coordinates.
        information{end+1} = table(repmat(run,64,1),repmat(window,64,1),repmat(kind,64,1), ...
            ix(:),jx(:),F(:),'VariableNames',{'Run','Window','Sensitivity','I','J','Gram'});
    end
end

function Z = wrench_matrix(c,shaft,scale,center)
if center, shaft = shaft-mean(shaft,2); end
G = reshape(c.B./scale,6,1,8).*reshape(shaft',1,[],8);
Z = reshape(G,[],8);
end

function Z = sensor_matrix(log,ticks,shaft,p,onsetGate)
% Linearize the plant and sensors along the recorded motion with commands
% held fixed. Initial state and constant sensor biases are free nuisances.
span = ticks(1):ticks(end);
stateJ = [zeros(12,8),eye(12),zeros(12,6)];
M = p.massFactor\(p.massFactor'\p.B);
stack = zeros(16*numel(ticks),26);
used = 0;
for k = span
    active = ~onsetGate || log.time(k)>=log.case.faultTime;
    [~,~,A,Ha] = auv_dynamics(log.truth(1:12,k),log.actualWrench(:,k),p,p.current);
    if log.sensor(1,k)
        H = [Ha;zeros(3,9),eye(3)];
        J = H*stateJ;
        J(1:3,1:8) = J(1:3,1:8)+active*(M(1:3,:).*shaft(:,k)');
        J(:,21:26) = eye(6);
        [stack,used] = append(stack,used,J,[p.sensor.accel*ones(3,1);p.sensor.gyro*ones(3,1)]);
        if log.sensor(2,k)
            [stack,used] = append(stack,used,stateJ(7:9,:),p.sensor.dvl);
        end
        if log.sensor(3,k)
            [stack,used] = append(stack,used,stateJ(3,:),p.sensor.depth);
        end
        if log.sensor(4,k)
            [stack,used] = append(stack,used,stateJ(1:3,:),p.sensor.usbl);
        end
    end
    if k==span(end), break, end
    G = zeros(12,26);
    G(7:12,1:8) = active*M.*((shaft(:,k)+shaft(:,k+1))/2)';
    d = A*stateJ+G;
    stateJ = stateJ+p.dt*(d+(p.dt/2)*A*d);
end
signal = stack(1:used,1:8);
nuisance = stack(1:used,9:end);
[U,S,~] = svd(nuisance,'econ');
sv = diag(S);
keep = sv>max(size(nuisance))*eps(sv(1));
Q = U(:,keep);
Z = signal-Q*(Q'*signal);
end

function [stack,used] = append(stack,used,J,sigma)
stack(used+(1:size(J,1)),:) = J./sigma;
used = used+size(J,1);
end
