function [s,varargout] = stage_c_eskf(action,varargin)
% Actuator-independent inertial navigation in NED with a body-local attitude error.
% s = stage_c_eskf('init',p) converts the legacy initial state and standard deviations.
% [s,F,Q] = stage_c_eskf('predict',s,imu,dt,p) uses an endpoint IMU sample.
% [s,innovation,H,G] = stage_c_eskf('update',s,event) applies one aiding event.
% R = stage_c_eskf('rotation',q) converts a unit quaternion to body-to-NED rotation.
% q is a scalar-first Hamilton quaternion. The true attitude is q * Exp(dtheta).
% Error coordinates are [position_NED; velocity_NED; attitude_body; ba; bg].
switch action
    case 'init'
        s = initialize(varargin{:});
        extra = {};
    case 'predict'
        [s,F,Q] = predict(varargin{:});
        extra = {F,Q};
    case 'update'
        [s,innovation,H,G] = update(varargin{:});
        extra = {innovation,H,G};
    case 'rotation'
        s = rotation(varargin{:});
        extra = {};
    otherwise
        error('AUV:StageCAction','Unknown ESKF action.');
end
varargout = extra(1:max(0,nargout-1));
end

function s = initialize(p)
x = p.initial(:);
sigma = p.initialStd(:);
assert(numel(x)==18 && isreal(x) && all(isfinite(x)) && ...
       numel(sigma)==18 && isreal(sigma) && all(isfinite(sigma) & sigma>=0), ...
       'AUV:StageCInput','Expected finite legacy initial state and standard deviations.');
euler = x(4:6);
R = ned_kinematics(euler);
bodyVelocity = x(7:9);
s.p = x(1:3);
s.v = R*bodyVelocity;
s.q = normalize(multiply(multiply(exponential([0;0;euler(3)]), ...
    exponential([0;euler(2);0])),exponential([euler(1);0;0])));
s.ba = x(13:15);
s.bg = x(16:18);

% Map the independent legacy coordinates into the local ESKF coordinates.
% Euler uncertainty also moves NED velocity when body velocity is nonzero.
roll = euler(1);
pitch = euler(2);
eulerToLocal = [1,0,-sin(pitch);0,cos(roll),sin(roll)*cos(pitch); ...
                0,-sin(roll),cos(roll)*cos(pitch)];
J = zeros(15,18);
J(1:3,1:3) = eye(3);
J(4:6,4:6) = -R*skew(bodyVelocity)*eulerToLocal;
J(4:6,7:9) = R;
J(7:9,4:6) = eulerToLocal;
J(10:15,13:18) = eye(6);
factor = J.*sigma';
s.P = checked_covariance(factor*factor');
end

function [s,F,Q] = predict(s,imu,dt,p)
assert(isscalar(dt) && isreal(dt) && isfinite(dt) && dt>=0, ...
    'AUV:StageCInput','IMU propagation interval must be finite and nonnegative.');
F = eye(15);
if dt == 0
    Q = zeros(15);
    return
end
imu = imu(:);
assert(numel(imu)==6 && isreal(imu) && all(isfinite(imu)), ...
    'AUV:StageCInput','Expected a finite specific-force and angular-rate sample.');

f = imu(1:3)-s.ba;
phi = dt*(imu(4:6)-s.bg);
halfIncrement = exponential(phi/2);
increment = exponential(phi);
halfRotation = rotation(halfIncrement);
midpointRotation = rotation(s.q)*halfRotation;
acceleration = midpointRotation*f+[0;0;p.gravity];
s.p = s.p+dt*s.v+(dt^2/2)*acceleration;
s.v = s.v+dt*acceleration;
s.q = normalize(multiply(s.q,increment));

% Differentiate the actual midpoint integration map. Constant sample noise
% and bias perturb the integration identically over this interval.
forceJacobian = midpointRotation*skew(f);
aJacobian = [-forceJacobian*halfRotation',-midpointRotation, ...
              (dt/2)*forceJacobian*right_jacobian(phi/2)];
F(1:3,4:6) = dt*eye(3);
F(1:3,7:15) = (dt^2/2)*aJacobian;
F(4:6,7:15) = dt*aJacobian;
F(7:9,7:9) = rotation(increment)';
F(7:9,13:15) = -dt*right_jacobian(phi);

% IMU readout standard deviations are per sample. Independent bias walks
% have standard deviations per sqrt(second) and enter the endpoint sample.
imuFactor = F(1:9,10:15).*p.imuStd(:)';
walkFactor = F(:,10:15).*(sqrt(dt)*p.biasWalkStd(:)');
Q = blkdiag(imuFactor*imuFactor',zeros(6))+walkFactor*walkFactor';
s.P = checked_covariance(F*s.P*F'+Q);
assert(all(isfinite([s.p;s.v])), ...
    'AUV:StageCState','ESKF position or velocity became nonfinite.');
end

function [s,innovation,H,G] = update(s,event)
measurement = event.value(:);
switch event.sensor
    case 'dvl'
        nedToBody = rotation(s.q)';
        prediction = nedToBody*s.v;
        H = [zeros(3),nedToBody,skew(prediction),zeros(3,6)];
    case 'depth'
        prediction = s.p(3);
        H = [0,0,1,zeros(1,12)];
    case 'usbl'
        prediction = s.p;
        H = [eye(3),zeros(3,12)];
    otherwise
        error('AUV:StageCSensor','Unknown ESKF aiding sensor.');
end
R = event.R;
dimension = numel(prediction);
assert(numel(measurement)==dimension && isreal(measurement) && all(isfinite(measurement)) && ...
       isequal(size(R),[dimension,dimension]) && isreal(R) && all(isfinite(R(:))), ...
       'AUV:StageCInput','Invalid aiding measurement or covariance.');
assert(norm(R-R','fro')<=16*eps(norm(R,'fro')), ...
    'AUV:StageCInput','Aiding measurement covariance must be symmetric.');
R = (R+R')/2;
[~,flag] = chol(R);
assert(flag==0,'AUV:StageCInput','Aiding measurement covariance must be positive definite.');

PH = s.P*H';
S = H*PH+R;
S = (S+S')/2;
L = chol(S,'lower');
gain = (L'\(L\PH'))';
residual = measurement-prediction;
whitened = L\residual;
innovation = struct('sensor',event.sensor,'residual',residual,'S',S,'nis',whitened'*whitened);
delta = gain*residual;
J = eye(15)-gain*H;
P = J*s.P*J'+gain*R*gain';

s.p = s.p+delta(1:3);
s.v = s.v+delta(4:6);
dtheta = delta(7:9);
s.q = normalize(multiply(s.q,exponential(dtheta)));
s.ba = s.ba+delta(10:12);
s.bg = s.bg+delta(13:15);
% Reset Log(Exp(-dtheta)*Exp(dtheta + error)) to the injected attitude.
G = eye(15);
G(7:9,7:9) = right_jacobian(dtheta);
s.P = checked_covariance(G*P*G');
end

function P = checked_covariance(P)
P = (P+P')/2;
assert(all(isfinite(P(:))),'AUV:StageCCovariance','ESKF covariance became nonfinite.');
[~,flag] = chol(P);
assert(flag==0,'AUV:StageCCovariance','ESKF covariance lost positive definiteness.');
end

function q = multiply(a,b)
av = a(2:4);
bv = b(2:4);
q = [a(1)*b(1)-av'*bv;a(1)*bv+b(1)*av+cross(av,bv)];
end

function q = normalize(q)
magnitude = norm(q);
assert(isfinite(magnitude) && magnitude>0,'AUV:StageCState','Invalid ESKF quaternion norm.');
q = q/magnitude;
end

function q = exponential(phi)
theta = norm(phi);
if theta > 0
    scale = sin(theta/2)/theta;
else
    scale = 1/2;
end
q = [cos(theta/2);scale*phi];
end

function R = rotation(q)
v = skew(q(2:4));
R = eye(3)+2*(q(1)*v+v*v);
end

function J = right_jacobian(phi)
theta2 = phi'*phi;
K = skew(phi);
if theta2 < 1e-4
    a = 1/2-theta2/24+theta2^2/720;
    b = 1/6-theta2/120+theta2^2/5040;
else
    theta = sqrt(theta2);
    a = (1-cos(theta))/theta2;
    b = (theta-sin(theta))/(theta*theta2);
end
J = eye(3)-a*K+b*K*K;
end
