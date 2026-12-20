function [filter, diagnostic] = ekf_estimator(filter, packet, intervalWrench, sampleWrench, dt, c, uncertainty)
if nargin < 7, uncertainty = []; end
diagnostic.nis = zeros(4,1);
diagnostic.valid = false(4,1);
x = filter.x;
P = filter.P;
stateFactor = zeros(18,0);
imuFactor = zeros(6,0);
if dt > 0
    [rate,~,A0] = auv_dynamics(x(1:12),intervalWrench,c,c.modelCurrent);
    mid = x(1:12)+dt*rate/2;
    [rate,~,Am] = auv_dynamics(mid,intervalWrench,c,c.modelCurrent);
    x(1:12) = x(1:12)+dt*rate;
    F = eye(18);
    F(1:12,1:12) = eye(12)+dt*Am*(eye(12)+dt*A0/2);
    % Simpson process-noise quadrature
    L = dt*[Am,zeros(12,6);zeros(6,18)];
    M = eye(18)+L/2+L*L/8;
    E = eye(18)+L+L*L/2;
    Qc = diag(c.ekf.processStd.^2);
    Q = dt*(Qc+4*M*Qc*M'+E*Qc*E')/6;
    P = F*P*F'+Q;
    if ~isempty(uncertainty)
        % Shared effectiveness uncertainty
        wrenchFactor = c.B.*uncertainty(:,1)';
        accelFactor = c.massFactor\(c.massFactor'\wrenchFactor);
        direct = [zeros(6,8);accelFactor];
        stateFactor = [dt*(direct+dt/2*Am*direct);zeros(6,8)];
        wrenchFactor = c.B.*uncertainty(:,2)';
        accelFactor = c.massFactor\(c.massFactor'\wrenchFactor);
        imuFactor = [accelFactor(1:3,:);zeros(3,8)];
    end
end
if ~isempty(packet.imu)
    [~,model,~,Ha] = auv_dynamics(x(1:12),sampleWrench,c,c.modelCurrent);
    H = [Ha,eye(3),zeros(3);zeros(3,9),eye(3),zeros(3),eye(3)];
    prediction = [model.specificForce;x(10:12)]+x(13:18);
    [x,P,diagnostic.nis(1)] = correct(x,P,packet.imu-prediction,H,c.ekf.Rimu,stateFactor,imuFactor);
    diagnostic.valid(1) = true;
else
    P = P+stateFactor*stateFactor';
end
indices = {7:9,3,1:3};
values = {packet.dvl,packet.depth,packet.usbl};
noise = {c.sensor.dvl^2*eye(3),c.sensor.depth^2,diag(c.sensor.usbl.^2)};
identity = eye(18);
recordResiduals = isfield(c,'stageC');
if recordResiduals, diagnostic.residuals=nan(3,3); end
for j = 1:3
    if ~isempty(values{j})
        idx = indices{j};
        if recordResiduals
            diagnostic.residuals(1:numel(idx),j) = values{j}-x(idx);
        end
        [x,P,diagnostic.nis(j+1)] = correct(x,P,values{j}-x(idx),identity(idx,:),noise{j});
        diagnostic.valid(j+1) = true;
    end
end
x(4:6) = wrap_angle(x(4:6));
filter.x = x;
filter.P = (P+P')/2;
[~,p] = chol(filter.P);
assert(p==0,'AUV:Covariance','EKF covariance lost positive definiteness.');
end

function [x,P,nis] = correct(x,P,error,H,R,G,D)
PH = P*H';
S = H*PH+R;
if nargin == 7 && ~isempty(G)
    predictedNoise = H*G+D;
    PH = PH+G*predictedNoise';
    S = S+predictedNoise*predictedNoise';
end
L = chol((S+S')/2,'lower');
factor = L\PH';
K = (L'\factor)';
whitened = L\error;
nis = whitened'*whitened;
x = x+K*error;
J = eye(size(P))-K*H;
P = J*P*J'+K*R*K';
if nargin == 7 && ~isempty(G)
    remainder = G-K*predictedNoise;
    P = P+remainder*remainder';
end
P = (P+P')/2;
end
