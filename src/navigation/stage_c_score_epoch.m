function [nees,marginal,physical] = stage_c_score_epoch(x,P,truth,inertial)
[R,T] = ned_kinematics(x(4:6));
Rt = ned_kinematics(truth(4:6));
relative = R'*Rt;
axisSin = 0.5*[relative(3,2)-relative(2,3);relative(1,3)-relative(3,1);relative(2,1)-relative(1,2)];
theta = atan2(norm(axisSin),(trace(relative)-1)/2);
if theta > pi-1e-6
    [V,D] = eig(relative);
    [~,j] = min(abs(diag(D)-1));
    axis = real(V(:,j));
    if axis'*axisSin < 0, axis=-axis; end
    rot = theta*axis;
else
    rot = axisSin/max(sinc_angle(theta),eps);
end
physical = [truth(1:3)-x(1:3); Rt*truth(7:9)-R*x(7:9);rot;truth(13:18)-x(13:18)];
if inertial
    nees = sum((chol(P,'lower')\physical).^2);
    common = P(1:9,1:9);
else
    J = zeros(9,18);
    J(1:3,1:3) = eye(3);
    J(4:6,4:6) = -R*skew(x(7:9))/T;
    J(4:6,7:9) = R;
    J(7:9,4:6) = eye(3)/T;
    common = J*P*J';
    e = truth-x;
    e(4:6)=wrap_angle(e(4:6));
    nees = sum((chol(P,'lower')\e).^2);
end
marginal = zeros(3,1);
for j=1:3
    ix=3*j-2:3*j;
    marginal(j)=sum((chol(common(ix,ix),'lower')\physical(ix)).^2);
end
end
function y=sinc_angle(x)
if x==0, y=1; else, y=sin(x)/x; end
end
