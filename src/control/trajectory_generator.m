function ref = trajectory_generator(t)
omega = 2*pi/40;
s = omega*t;
radius = 3.1;
ref.pose = [radius*sin(s);radius*(1-cos(s));2+0.115*t; ...
            0.09*sin(2*s);0.11*cos(s);s+0.22*sin(2*s)];
ref.velocity = [radius*omega*cos(s);radius*omega*sin(s);0.115];
ref.accel = radius*omega^2*[-sin(s);cos(s);0];
eulerRate = [0.18*cos(2*s);-0.11*sin(s);1+0.44*cos(2*s)]*omega;
eulerAccel = [-0.36*sin(2*s);-0.11*cos(s);-0.88*sin(2*s)]*omega^2;
[~,T,~,dT] = ned_kinematics(ref.pose(4:6));
Tdot = dT(:,:,1)*eulerRate(1)+dT(:,:,2)*eulerRate(2);
ref.omega = T\eulerRate;
ref.angularAccel = T\(eulerAccel-Tdot*ref.omega);
ref.eulerRate = eulerRate;
ref.pose(4:6) = wrap_angle(ref.pose(4:6));
end
