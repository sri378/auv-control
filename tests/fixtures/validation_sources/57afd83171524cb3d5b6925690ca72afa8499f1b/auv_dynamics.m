function [dx, terms, A, Haccel] = auv_dynamics(x, wrench, c, current)
% x = [NED position; ZYX Euler angles; body linear and angular velocity].
euler = x(4:6);
nu = x(7:12);
v = nu(1:3);
w = nu(4:6);
if nargout > 2
    [R,T,dR,dT] = ned_kinematics(euler);
else
    [R,T] = ned_kinematics(euler);
end
vc = R'*current;
relative = nu-[vc;zeros(3,1)];
vcDot = -skew(w)*vc;
gravityBody = R'*[0;0;c.gravity];
weight = c.mass*gravityBody;
buoyancy = (c.buoyancy/c.gravity)*gravityBody;
restoring = [buoyancy-weight;skew(c.cb)*buoyancy-skew(c.cg)*weight];
crb = coriolis(c.MRB*nu);
ca = coriolis(c.MA*relative);
drag = (c.linearDrag+c.quadDrag.*abs(relative)).*relative;
biasWrench = crb*nu+ca*relative+drag+restoring-c.MA(:,1:3)*vcDot;
nuDot = mass_solve(c,wrench-biasWrench);
dx = [R*v;T*w;nuDot];
if nargout > 1
    terms = struct('R',R,'T',T,'CRB',crb,'CA',ca,'drag',drag, ...
        'restoring',restoring,'biasWrench',biasWrench, ...
        'specificForce',nuDot(1:3)+skew(w)*v-gravityBody);
end
if nargout > 2
    A = zeros(12);
    dCurrent = zeros(3);
    dGravity = zeros(3);
    for j = 1:3
        A(1:3,3+j) = dR(:,:,j)*v;
        A(4:6,3+j) = dT(:,:,j)*w;
        dCurrent(:,j) = dR(:,:,j)'*current;
        dGravity(:,j) = dR(:,:,j)'*[0;0;c.gravity];
    end
    A(1:3,7:9) = R;
    A(4:6,10:12) = T;
    dragSlope = diag(c.linearDrag+2*c.quadDrag.*abs(relative));
    addedSlope = coriolis_slope(c.MA,relative,ca)+dragSlope;
    restoringSlope = [(c.buoyancy/c.gravity-c.mass)*eye(3); ...
        (c.buoyancy/c.gravity)*skew(c.cb)-c.mass*skew(c.cg)];
    biasAngle = -addedSlope(:,1:3)*dCurrent+restoringSlope*dGravity ...
        +c.MA(:,1:3)*skew(w)*dCurrent;
    biasVelocity = coriolis_slope(c.MRB,nu,crb)+addedSlope;
    biasVelocity(:,4:6) = biasVelocity(:,4:6)-c.MA(:,1:3)*skew(vc);
    A(7:12,4:12) = -mass_solve(c,[biasAngle,biasVelocity]);
    Haccel = A(7:9,:);
    Haccel(:,4:6) = Haccel(:,4:6)-dGravity;
    Haccel(:,7:9) = Haccel(:,7:9)+skew(w);
    Haccel(:,10:12) = Haccel(:,10:12)-skew(v);
end
end

function C = coriolis(momentum)
P = -skew(momentum(1:3));
C = [zeros(3),P;P,-skew(momentum(4:6))];
end

function J = coriolis_slope(M,nu,C)
V = skew(nu(1:3));
W = skew(nu(4:6));
J = C+[W*M(1:3,:);V*M(1:3,:)+W*M(4:6,:)];
end

function x = mass_solve(c,b)
x = c.massFactor\(c.massFactor'\b);
end
