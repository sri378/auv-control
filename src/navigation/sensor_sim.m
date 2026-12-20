function [packet, state] = sensor_sim(tick, x, specificForce, state, c, usblAvailable)
imuDue = mod(tick,c.period.imu)==0;
packet = struct('tick',tick,'time',tick*c.dt,'imu',[],'dvl',[],'depth',[],'usbl',[]);
if imuDue
    j = tick/c.period.imu+1;
    if tick > 0
        walk = sqrt(c.dt*c.period.imu)*[repmat(c.sensor.accelWalk,3,1); ...
                                       repmat(c.sensor.gyroWalk,3,1)];
        state.bias = state.bias+walk.*state.walk(:,j);
    end
    sigma = [repmat(c.sensor.accel,3,1);repmat(c.sensor.gyro,3,1)];
    packet.imu = [specificForce;x(10:12)]+state.bias+sigma.*state.imu(:,j);
end
if mod(tick,c.period.dvl)==0
    packet.dvl = x(7:9)+c.sensor.dvl*state.dvl(:,tick/c.period.dvl+1);
end
if mod(tick,c.period.depth)==0
    packet.depth = x(3)+c.sensor.depth*state.depth(tick/c.period.depth+1);
end
if usblAvailable && mod(tick,c.period.usbl)==0
    packet.usbl = x(1:3)+c.sensor.usbl.*state.usbl(:,tick/c.period.usbl+1);
end
end
