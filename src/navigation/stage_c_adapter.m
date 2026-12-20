function [x,R] = stage_c_adapter(s,imu)
imu = imu(:);
assert(numel(imu)==6 && isreal(imu) && all(isfinite(imu)), ...
    'AUV:StageCInput','Expected the current specific-force and angular-rate sample.');
R = eskf('rotation',s.q);
horizontal = hypot(R(1,1),R(2,1));
pitch = atan2(-R(3,1),horizontal);
if horizontal > 16*eps
    roll = atan2(R(3,2),R(3,3));
    yaw = atan2(R(2,1),R(1,1));
else
    roll = 0;
    yaw = atan2(-R(1,2),R(2,2));
end
x = [s.p;wrap_angle([roll;pitch;yaw]);R'*s.v;imu(4:6)-s.bg;s.ba;s.bg];
end
