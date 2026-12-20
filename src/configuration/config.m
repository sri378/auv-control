function c = config()
c.dt = 1/200;
c.duration = 40;
c.period = struct('imu',2,'dvl',10,'depth',20,'usbl',100,'control',4);
c.gravity = 9.81;
c.mass = 145;
c.inertiaCG = diag([12 19 23]);
c.cg = [0;0;0.025];
c.cb = [0;0;-0.035];
c.buoyancy = c.mass*c.gravity;
c.MA = diag([38 69 83 4 8 9]);
S = skew(c.cg);
c.MRB = [c.mass*eye(3), -c.mass*S; c.mass*S, c.inertiaCG-c.mass*S*S];
c.M = c.MRB+c.MA;
c.massFactor = chol(c.M);
c.linearDrag = [34;49;57;8;11;12];
c.quadDrag = [47;74;83;8;12;14];
c.modelCurrent = [0.14;-0.07;0.02];

c.thruster.position = [0.55 0.55 -0.55 -0.55 0.45 0.45 -0.45 -0.45;
                       0.34 -0.34 0.34 -0.34 0.30 -0.30 0.30 -0.30;
                       0 0 0 0 0 0 0 0];
c.thruster.direction = [[ones(1,4);-1 1 1 -1;zeros(1,4)]/sqrt(2), ...
                         [zeros(2,4);ones(1,4)]];
c.B = [c.thruster.direction;cross(c.thruster.position,c.thruster.direction,1)];
c.thruster.low = -[105*ones(4,1);85*ones(4,1)];
c.thruster.high = [145*ones(4,1);115*ones(4,1)];
c.thruster.slew = [420*ones(4,1);360*ones(4,1)];
c.thruster.lag = 0.075;

c.sensor.gyro = 0.003;
c.sensor.accel = 0.035;
c.sensor.dvl = 0.020;
c.sensor.depth = 0.025;
c.sensor.usbl = [0.14;0.14;0.18];
c.sensor.accelWalk = 0.0015;
c.sensor.gyroWalk = 0.00012;
c.sensor.accelBias = 0.030;
c.sensor.gyroBias = 0.004;
c.ekf.initialStd = [0.14*ones(3,1);0.035*ones(3,1);0.08*ones(3,1); ...
                     0.022*ones(3,1);c.sensor.accelBias*ones(3,1);c.sensor.gyroBias*ones(3,1)];
c.ekf.processStd = [zeros(6,1);0.23*ones(3,1);0.30*ones(3,1); ...
                     c.sensor.accelWalk*ones(3,1);c.sensor.gyroWalk*ones(3,1)];
c.ekf.Rimu = diag([repmat(c.sensor.accel^2,1,3),repmat(c.sensor.gyro^2,1,3)]);
c.positionGain = [0.92;0.92;1.15];
c.attitudeGain = [1.65;1.65;1.4];
c.velocityGain = [2.9;2.9;3.2;4.1;4.1;3.8];
c.alloc.scale = [100;100;100;40;40;70];
c.alloc.lambda = 0.002;
c.alloc.probeAmplitude = 20;
c.alloc.effort = 0;
c.alloc.variation = 0;
c.alloc.probePenalty = 0;
c.alloc.probeFrequency = [0.72;0.91];
% Signed bank null modes
c.alloc.probeModes = [1 0;1 0;-1 0;-1 0;0 1;0 -1;0 -1;0 1];
c.obs.filterTime = 0.14;
c.obs.window = 2.4;
c.obs.interval = 0.10;
c.obs.scale = [9;9;10;2;3;4];
c.obs.minRms = 0.7;
c.obs.minSingular = 0.23;
c.obs.minLoss = 0.23;
c.obs.minScore = 0.15;
c.obs.minGap = 0.07;
c.obs.persistence = 3;
c.obs.ridge = 0.03;
c.obs.healthBlend = 0.32;
c.ekf.faultAware = false;
c.ekf.healthUncertainty = false;
c.obs.refineHealth = false;
c.alloc.probeAfter = c.alloc.probeAmplitude;
c.benchmarkSeed = 177;
c.smokeSeeds = 101:105;
c.finalSeeds = 4201:4220;
end
