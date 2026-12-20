function [R,T,dR,dT] = ned_kinematics(euler)
% Body to NED rotation and body angular velocity to ZYX Euler rates.
phi = euler(1); theta = euler(2); psi = euler(3);
cp = cos(phi); sp = sin(phi); ct = cos(theta); st = sin(theta);
cy = cos(psi); sy = sin(psi);
Rx = [1 0 0;0 cp -sp;0 sp cp];
Ry = [ct 0 st;0 1 0;-st 0 ct];
Rz = [cy -sy 0;sy cy 0;0 0 1];
R = Rz*Ry*Rx;
tt = st/ct;
T = [1 sp*tt cp*tt;0 cp -sp;0 sp/ct cp/ct];
if nargout > 2
    dR = cat(3,R*skew([1;0;0]),Rz*Ry*skew([0;1;0])*Rx,skew([0;0;1])*R);
    dT = cat(3,[0 cp*tt -sp*tt;0 -sp -cp;0 cp/ct -sp/ct], ...
        [0 sp/ct^2 cp/ct^2;0 0 0;0 sp*tt/ct cp*tt/ct],zeros(3));
end
end
